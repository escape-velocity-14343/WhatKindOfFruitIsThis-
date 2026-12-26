package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;

import org.firstinspires.ftc.teamcode.subsystems.robot.Robot;
import org.firstinspires.ftc.teamcode.subsystems.robot.StaticValues;
import org.firstinspires.ftc.teamcode.subsystems.commandGroups.ShootCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.drive.PedroGoToPointCommand;
import org.firstinspires.ftc.teamcode.subsystems.drive.GoToPointWithDefaultCommand;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.LowerRampCommand;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.RaiseRampCommand;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.apriltag.DefaultTipDetectionCommand;


public abstract class Auto3Tip extends Robot {
    public static double intakePhaseSeconds = 10;

    public void run(boolean isRed) throws InterruptedException {
        ShooterSubsystem.isAuton = false;
        StaticValues.rightGoalIsUp = true;
        initialize();

        Pose2d opening = waypoint(-15, -64, 90);
        pinpoint.setPose(waypoint(-17.2, -63.6, 90));
        toPoint = new PedroGoToPointCommand(hardwareMap, drive, pinpoint, opening);
        drive.setDefaultCommand(toPoint);
        vision.setDefaultCommand(new DefaultTipDetectionCommand(vision));

        CommandScheduler.getInstance().schedule(new SequentialCommandGroup(
                new ShootCommandGroup(intake, transfer, shooter, 1700),
                // Move away from the wall before turning into the garden.
                go(-15, -54, 90, 2),
                go(-59, -45, -90, 2),
                go(-62.3, -60, -90, .75),
                new WaitCommand(1000),
                go(-42, -49, -90, 2),
                go(-42, 48, 90, 2),
                new ShootCommandGroup(intake, transfer, shooter, 1500),
                practicePickup(),

                // Lower the ramp before closing the gap to the flower.
                go(-23.5, 43, 90, 1.5),
                new LowerRampCommand(ramp),
                new WaitCommand(450),
                go(-23.5, 50.5, 90, .75),
                new WaitCommand(1100),
                go(-23.5, 43, 90, 1.5),
                new RaiseRampCommand(ramp),
                shootAfterNorthFlower(),

                go(-42.5, -23.4, 180, 1.5),
                new LowerRampCommand(ramp),
                new WaitCommand(450),
                go(-50.5, -23.4, 180, .75),
                new WaitCommand(1100),
                go(-42.5, -23.4, 180, 1.5),
                new RaiseRampCommand(ramp),
                // The flower standoff is too close to the south hive for a clean shot.
                go(-46, -47, 180, .75),
                new WaitCommand(150),
                new ShootCommandGroup(intake, transfer, shooter, 1600),
                go(-51, 22, 180, 1.5),
                go(-59, 31, 180, 1)
        ));
        waitForStart();
        while (opModeIsActive()){
            update();
            shooter.update(pinpoint.getPose(), pinpoint.getVelocityBetter());
            telemetry.addData("flywheel TARGET velocity", shooter.flywheel.getCurrentTargetVelocity());
            telemetry.addData("flywheel REAL velocity", shooter.flywheel.getCurrentVelocity());


            telemetry.addData("auto offset", ShooterConstants.autoOffset);

            telemetry.addData("hive state", vision.aprilTag.redHiveState);
        }
    }

    protected boolean usePracticePollen() {
        return false;
    }

    private SequentialCommandGroup practicePickup() {
        if (!usePracticePollen()) return new SequentialCommandGroup(new WaitCommand(0));
        return new SequentialCommandGroup(
                go(-35, 31, 180, 1.5),
                go(-46, 31, 180, .5),
                new WaitCommand(1050),
                go(-44, 47, 180, 1.5),
                new ShootCommandGroup(intake, transfer, shooter, 1550)
        );
    }

    private SequentialCommandGroup shootAfterNorthFlower() {
        if (!usePracticePollen()) {
            return new SequentialCommandGroup(
                    go(-42, 48, 90, 2),
                    new ShootCommandGroup(intake, transfer, shooter, 1900)
            );
        }
        return new SequentialCommandGroup(
                go(-42, 43, 90, 2),
                go(-42, -34, 90, 2),
                go(-46, -47, 90, 1),
                new ShootCommandGroup(intake, transfer, shooter, 1650)
        );
    }

    private static Pose2d waypoint(double x, double y, double heading) {
        return new Pose2d(x, y, Rotation2d.fromDegrees(heading));
    }

    private GoToPointWithDefaultCommand go(double x, double y, double heading, double tolerance) {
        return new GoToPointWithDefaultCommand(waypoint(x, y, heading), toPoint, tolerance, 6);
    }
}
