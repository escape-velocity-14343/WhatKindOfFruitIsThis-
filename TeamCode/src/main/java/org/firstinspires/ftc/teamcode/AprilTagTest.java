package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.vision.apriltag.ApriltagSubsystem;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

/**
 * Dedicated AprilTag test OpMode. All logging is plain telemetry
 * (Driver Station + FTC Dashboard via MultipleTelemetry); no Fateweaver.
 *
 * <p>Constructs {@link ApriltagSubsystem} directly on {@link VisionPortal#DEFAULT_VIEW_CONTAINER_ID}
 * (does NOT re-enable AprilTag inside VisionSubsystem; intakeCam stays the only VisionSubsystem
 * camera for now).
 *
 * <p>BIOBUZZ (DECODE) AprilTags are mounted on the moving HIVE. The poses/ftcPose values logged
 * here are camera-to-tag relative measurements useful for aiming and logging — NOT absolute field
 * localization.
 *
 * <p>Controls: D-pad Up stops live view, D-pad Down resumes it.
 */
@TeleOp(name = "AprilTag Test", group = "Vision")
@Config
public class AprilTagTest extends LinearOpMode {

    /** Manual exposure applied at startup, microseconds (same starting point as IntakeVisionTest). */
    public static int EXPOSURE_US = 670;
    public static int EXPOSURE_TIMEOUT_MS = 10000;
    public static int EXPOSURE_MAX_ATTEMPTS = 670;

    private ApriltagSubsystem aprilTag;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(FtcDashboard.getInstance().getTelemetry(), telemetry);

        // "RED" is a placeholder team; this test OpMode is for detection/pose logging, not hive-state use.
        aprilTag = new ApriltagSubsystem(hardwareMap, VisionPortal.DEFAULT_VIEW_CONTAINER_ID, telemetry, "RED");

        telemetry.addLine("AprilTag Test: waiting for shooterCam to stream...");
        telemetry.update();
        boolean streaming = aprilTag.waitForStreaming(aprilTag.getVisionPortal(), EXPOSURE_TIMEOUT_MS);
        boolean exposureSet = aprilTag.waitForSetExposure(EXPOSURE_US, EXPOSURE_TIMEOUT_MS, EXPOSURE_MAX_ATTEMPTS);

        telemetry.addLine("AprilTag Test: ready. Press START when ready.");
        telemetry.addData("Streaming started", streaming);
        telemetry.addData("Exposure set", exposureSet);
        telemetry.addData("Exposure (us, requested)", EXPOSURE_US);
        telemetry.update();
        waitForStart();

        ElapsedTime loopTimer = new ElapsedTime();
        while (opModeIsActive()) {
            // Runs CameraBase periodic (FPS/status telemetry) and populates tag-relative poses.
            aprilTag.periodic();

            handleControls();
            logEverything();

            telemetry.addData("Loop time (ms)", loopTimer.milliseconds());
            telemetry.update();
            loopTimer.reset();
            sleep(20);
        }
    }

    private void handleControls() {
        if (gamepad1.dpad_up) {
            aprilTag.getVisionPortal().stopLiveView();
        }
        if (gamepad1.dpad_down) {
            aprilTag.getVisionPortal().resumeLiveView();
        }
    }

    private void logEverything() {
        VisionPortal portal = aprilTag.getVisionPortal();
        List<AprilTagDetection> detections = aprilTag.getDetections();
        List<Pose2d> poses = aprilTag.poses;

        telemetry.addData("Camera state", portal != null ? portal.getCameraState().toString() : "null");
        telemetry.addData("FPS", portal != null ? String.format("%.1f", portal.getFps()) : "null");
        telemetry.addData("Detection count", detections.size());
        telemetry.addData("Pose count (tag-relative)", poses.size());

        for (int i = 0; i < detections.size(); i++) {
            AprilTagDetection d = detections.get(i);
            String prefix = "Tag[" + i + "]";
            if (d == null) {
                telemetry.addData(prefix, "null detection");
                continue;
            }

            if (d instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) d;
                telemetry.addData(prefix + "/id", single.id);
                telemetry.addData(prefix + "/name", (single.metadata != null && single.metadata.name != null) ? single.metadata.name : "(unknown metadata)");
            } else if (d instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) d;
                telemetry.addData(prefix + "/cluster%", cluster.percentClusterFound);
                telemetry.addData(prefix + "/name", (cluster.metadata != null && cluster.metadata.name != null) ? cluster.metadata.name : "(unknown metadata)");
            } else {
                telemetry.addData(prefix + "/type", d.getClass().getSimpleName());
            }

            if (d.ftcPose != null) {
                telemetry.addData(prefix + "/xyz (in)", String.format("%.2f, %.2f, %.2f", d.ftcPose.x, d.ftcPose.y, d.ftcPose.z));
                telemetry.addData(prefix + "/yaw/pitch/roll (deg)", String.format("%.2f, %.2f, %.2f", d.ftcPose.yaw, d.ftcPose.pitch, d.ftcPose.roll));
                telemetry.addData(prefix + "/range/bearing/elevation", String.format("%.2f, %.2f, %.2f", d.ftcPose.range, d.ftcPose.bearing, d.ftcPose.elevation));
            } else {
                telemetry.addData(prefix + "/ftcPose", "null");
            }

            if (i < poses.size()) {
                Pose2d pose = poses.get(i);
                telemetry.addData(prefix + "/tag-relative Pose2d", String.format("x=%.2f in, y=%.2f in, yaw=%.2f deg",
                        pose.getX(), pose.getY(), pose.getRotation().getDegrees()));
            } else {
                telemetry.addData(prefix + "/tag-relative Pose2d", "(unavailable)");
            }
        }

        if (detections.isEmpty()) {
            telemetry.addLine("No AprilTags detected. Confirm shooterCam is plugged in and BioBuzz tags are in view.");
        }
    }
}
