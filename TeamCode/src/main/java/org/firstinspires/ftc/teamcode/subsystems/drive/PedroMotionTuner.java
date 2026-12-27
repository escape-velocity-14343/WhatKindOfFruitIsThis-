package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;

/**
 * Measures the four motion constants used by PedroConstants on the real robot.
 * Put the robot in a clear area; each test drives up to maxDistanceInches, then coasts.
 */
@TeleOp(name = "Pedro Motion Tuner", group = "Tuning")
@Config
public class PedroMotionTuner extends LinearOpMode {
    public static double testPower = 1.0;
    public static double maxDistanceInches = 48.0;
    public static double maxDriveSeconds = 2.0;

    private DcMotor frontLeft, backLeft, frontRight, backRight;
    private PinpointSubsystem pinpoint;
    private double forwardSpeed, lateralSpeed;
    private double forwardDeceleration, lateralDeceleration;

    @Override
    public void runOpMode() {
        pinpoint = new PinpointSubsystem(hardwareMap);
        frontLeft = hardwareMap.dcMotor.get("driveFrontLeft");
        backLeft = hardwareMap.dcMotor.get("driveBackLeft");
        frontRight = hardwareMap.dcMotor.get("driveFrontRight");
        backRight = hardwareMap.dcMotor.get("driveBackRight");
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addLine("Clear 6+ feet of floor in the direction of travel.");
        telemetry.addLine("A: forward test   B: left strafe test");
        telemetry.addLine("Release the button between tests. Stop ends motion immediately.");
        telemetry.update();
        waitForStart();

        boolean lastA = false, lastB = false;
        try {
            while (opModeIsActive()) {
                pinpoint.periodic();
                if (gamepad1.a && !lastA) runTest(false);
                if (gamepad1.b && !lastB) runTest(true);
                lastA = gamepad1.a;
                lastB = gamepad1.b;
                showResults();
                idle();
            }
        } finally {
            setDrive(0, 0, 0, 0);
        }
    }

    private void runTest(boolean lateral) {
        pinpoint.periodic();
        Pose2d start = pinpoint.getPose();
        double heading = start.getRotation().getRadians();
        double startTime = getRuntime();
        double peakSpeed = 0;

        // Run open loop, using Pinpoint only for the distance limit and velocity measurement.
        while (opModeIsActive() && getRuntime() - startTime < maxDriveSeconds
                && Math.abs(distanceAlong(start, pinpoint.getPose(), heading, lateral)) < maxDistanceInches) {
            double power = Math.max(0, Math.min(1, testPower));
            // Measured on this robot: the all-positive pattern strafes left,
            // while the mixed pattern drives backward. Reverse it for forward.
            if (lateral) setDrive(power, power, power, power);
            else setDrive(power, -power, -power, power);
            pinpoint.periodic();
            peakSpeed = Math.max(peakSpeed, Math.abs(speedAlong(heading, lateral)));
            idle();
        }

        pinpoint.periodic();
        double releaseSpeed = Math.abs(speedAlong(heading, lateral));
        Pose2d releasePose = pinpoint.getPose();
        setDrive(0, 0, 0, 0);

        // Coast until nearly stopped; cap the wait so a bad sensor cannot hang the OpMode.
        double coastStart = getRuntime();
        while (opModeIsActive() && getRuntime() - coastStart < 2.5) {
            pinpoint.periodic();
            if (getRuntime() - coastStart > 0.2 && Math.abs(speedAlong(heading, lateral)) < 2.0) break;
            idle();
        }
        double coastDistance = Math.abs(distanceAlong(releasePose, pinpoint.getPose(), heading, lateral));
        // v² = 2ad. Negative sign matches Pedro's zero-power acceleration convention.
        double deceleration = releaseSpeed > 5 && coastDistance > 0.5
                ? -releaseSpeed * releaseSpeed / (2 * coastDistance) : Double.NaN;
        if (lateral) {
            lateralSpeed = peakSpeed;
            lateralDeceleration = deceleration;
        } else {
            forwardSpeed = peakSpeed;
            forwardDeceleration = deceleration;
        }
    }

    private double distanceAlong(Pose2d origin, Pose2d current, double heading, boolean lateral) {
        double dx = current.getX() - origin.getX();
        double dy = current.getY() - origin.getY();
        return lateral ? -dx * Math.sin(heading) + dy * Math.cos(heading)
                : dx * Math.cos(heading) + dy * Math.sin(heading);
    }

    private double speedAlong(double heading, boolean lateral) {
        Pose2d velocity = pinpoint.getVelocity();
        return lateral ? -velocity.getX() * Math.sin(heading) + velocity.getY() * Math.cos(heading)
                : velocity.getX() * Math.cos(heading) + velocity.getY() * Math.sin(heading);
    }

    private void setDrive(double fl, double bl, double fr, double br) {
        frontLeft.setPower(fl);
        backLeft.setPower(bl);
        frontRight.setPower(fr);
        backRight.setPower(br);
    }

    private void showResults() {
        telemetry.addLine("A: forward   B: left strafe");
        telemetry.addData("forwardVelocity (in/s)", forwardSpeed);
        telemetry.addData("lateralVelocity (in/s)", lateralSpeed);
        telemetry.addData("forwardZeroPowerAcceleration (in/s²)", forwardDeceleration);
        telemetry.addData("lateralZeroPowerAcceleration (in/s²)", lateralDeceleration);
        telemetry.addLine("NaN = insufficient speed/distance; repeat test.");
        telemetry.addLine("Copy repeatable results into PedroConstants.java.");
        telemetry.update();
    }
}
