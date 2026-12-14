package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.VisionPortal.ColorRange;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.FlowerRampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.intake.IntakeCameraSubsystem;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor.Blob;
import org.opencv.core.RotatedRect;
import org.opencv.core.Scalar;

import java.util.List;

/**
 * Dedicated intake-camera logging test OpMode. All logging is plain
 * telemetry (Driver Station + FTC Dashboard via MultipleTelemetry);
 * this codebase's vision path no longer uses Fateweaver.
 *
 * <p>Unlike {@link VisionTest} (which builds a throwaway copy of the intake
 * processor), this runs the real {@link IntakeCameraSubsystem}, so its
 * dashboard HSV tunables and per-loop periodic logging
 * ({@code Vision/IntakeCam/...} telemetry keys) apply.
 *
 * <p>On top of the subsystem's logging, this OpMode adds per-blob details,
 * totals, the live dashboard tunable values, and the converted OpenCV
 * ranges to telemetry.
 *
 * <p>Controls: D-pad Up stops live view, D-pad Down resumes it,
 * D-pad Left disables the processor, D-pad Right enables it.
 */
@TeleOp(name = "Intake Vision Test", group = "Vision")
@Config
public class IntakeVisionTest extends LinearOpMode {

    /** Manual exposure applied at startup, microseconds (matches the old VisionTest intake setup). */
    public static int EXPOSURE_US = 670;
    public static int EXPOSURE_TIMEOUT_MS = 10000;
    public static int EXPOSURE_MAX_ATTEMPTS = 670;
    public static double headingP = 0.005;
    public static double translationPower = 0.0;
    public static double perPixelAngleMult = 0.00435 / 2.0;
    public static double baseRotationPower = 0.2;

    private static final int MAX_LOGGED_BLOBS = 10;

    private IntakeCameraSubsystem intakeCam;
    private boolean processorEnabled = true;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(FtcDashboard.getInstance().getTelemetry(), telemetry);

        intakeCam = new IntakeCameraSubsystem(hardwareMap, VisionPortal.DEFAULT_VIEW_CONTAINER_ID, telemetry);
        PinpointSubsystem pinpoint = new PinpointSubsystem(hardwareMap);
        MecanumDriveSubsystem drive = new MecanumDriveSubsystem(hardwareMap, () -> pinpoint.getPose().getRotation().getRadians());
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        FlowerRampSubsystem flower = new FlowerRampSubsystem(hardwareMap);
        flower.raise();

        telemetry.addLine("Intake Vision Test: waiting for intakeCam to stream...");
        telemetry.update();
        boolean streaming = intakeCam.waitForStreaming(intakeCam.getVisionPortal(), EXPOSURE_TIMEOUT_MS);
        boolean exposureSet = intakeCam.waitForSetExposure(EXPOSURE_US, EXPOSURE_TIMEOUT_MS, EXPOSURE_MAX_ATTEMPTS);

        telemetry.addLine("Intake Vision Test: ready. Press START when ready.");
        telemetry.addData("Streaming started", streaming);
        telemetry.addData("Exposure set", exposureSet);
        telemetry.addData("Exposure (us, requested)", EXPOSURE_US);
        telemetry.update();
        waitForStart();

        PIDController headingPID = new PIDController(headingP, 0, 0);

        ElapsedTime loopTimer = new ElapsedTime();
        while (opModeIsActive()) {
            // Runs CameraBase periodic (FPS/status telemetry), applies dashboard
            // color tunables, and telemetry-logs blob count + largest blob.
            intakeCam.periodic();

            handleControls();
            logEverything();

            telemetry.addData("Loop time (ms)", loopTimer.milliseconds());
            telemetry.update();
            loopTimer.reset();

            intake.on();

            if (!intakeCam.getBlobs().isEmpty()) {

                Blob biggestBlob = intakeCam.getBlobs().get(0);
                RotatedRect bigBlob = biggestBlob.getBoxFit();

                // angle pid on x
                headingPID.setPID(headingP, 0, 0);
                double heading = headingPID.calculate(bigBlob.center.x, IntakeCameraSubsystem.config.width / 2.0);

                double angle = bigBlob.center.x - IntakeCameraSubsystem.config.width / 2.0;
                angle *= perPixelAngleMult;

                drive.drive(0, Math.cos(angle) * translationPower, heading);

            } else {
                drive.drive(0, 0, baseRotationPower);
            }
        }
    }

    private void handleControls() {
        if (gamepad1.dpad_up) {
            intakeCam.getVisionPortal().stopLiveView();
        }
        if (gamepad1.dpad_down) {
            intakeCam.getVisionPortal().resumeLiveView();
        }
        if (gamepad1.dpad_left && processorEnabled) {
            intakeCam.setProcessorEnabled(false);
            processorEnabled = false;
        }
        if (gamepad1.dpad_right && !processorEnabled) {
            intakeCam.setProcessorEnabled(true);
            processorEnabled = true;
        }
    }

    private void logEverything() {
        VisionPortal portal = intakeCam.getVisionPortal();
        List<Blob> blobs = intakeCam.getBlobs();

        logCameraAndBlobs(portal, blobs);
        logTunables();
        logConvertedRanges();
    }

    private void logCameraAndBlobs(VisionPortal portal, List<Blob> blobs) {
        // Camera health
        telemetry.addData("Camera state", portal.getCameraState().toString());
        telemetry.addData("FPS", String.format("%.1f", portal.getFps()));
        telemetry.addData("Processor enabled", processorEnabled);

        // Blob summary (subsystem periodic() also telemetry-logs these under
        // Vision/IntakeCam/... keys; totals here cover all blobs)
        long totalArea = 0;
        for (Blob b : blobs) totalArea += b.getContourArea();
        telemetry.addData("Blobs", blobs.size());
        telemetry.addData("Total blob area", totalArea);

        // Per-blob telemetry lines (largest first; processor sorts by area)
        int logged = Math.min(blobs.size(), MAX_LOGGED_BLOBS);
        for (int i = 0; i < logged; i++) {
            Blob b = blobs.get(i);
            telemetry.addData("Blob #" + i, String.format("area=%d center=(%d,%d) r=%.1f",
                    b.getContourArea(),
                    Math.round(b.getCircle().getX()),
                    Math.round(b.getCircle().getY()),
                    b.getCircle().getRadius()));
            if (i == 0) {
                // Density/aspect ratio cost extra contour math; only pay it for the largest blob.
                telemetry.addData("Largest blob density", String.format("%.2f", b.getDensity()));
                telemetry.addData("Largest blob aspect", String.format("%.2f", b.getAspectRatio()));
            }
        }
        if (blobs.size() > logged) {
            telemetry.addData("...and more blobs", blobs.size() - logged + " not shown (capped at " + MAX_LOGGED_BLOBS + ")");
        }
        if (blobs.isEmpty()) {
            telemetry.addLine("No blobs — check HSV tunables on the dashboard.");
        }
    }

    private void logTunables() {
        telemetry.addData("Yellow range (deg/%/%)", String.format("%.0f-%.0f, %.1f-%.1f, %.1f-%.1f",
                IntakeCameraSubsystem.yellowMinHueDeg, IntakeCameraSubsystem.yellowMaxHueDeg,
                IntakeCameraSubsystem.yellowMinSaturationPct, IntakeCameraSubsystem.yellowMaxSaturationPct,
                IntakeCameraSubsystem.yellowMinValuePct, IntakeCameraSubsystem.yellowMaxValuePct));
    }

    private void logConvertedRanges() {
        List<ColorRange> ranges = IntakeCameraSubsystem.buildColorRanges();
        telemetry.addData("OpenCV range count", ranges.size());
        for (int i = 0; i < ranges.size(); i++) {
            Scalar min = ranges.get(i).getMin();
            Scalar max = ranges.get(i).getMax();
            telemetry.addData("OpenCV range #" + i, String.format("H %.0f-%.0f S %.0f-%.0f V %.0f-%.0f",
                    min.val[0], max.val[0], min.val[1], max.val[1], min.val[2], max.val[2]));
        }
    }
}
