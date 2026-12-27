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
        pinpoint.setPose(waypoint(-17.2, -72 + 360 / 25.4 / 2, 90));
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
                go(-58, 49, 90, 1),
                new ShootCommandGroup(intake, transfer, shooter, 1500),
                collectTileLinePollen(),

                // Lower the ramp before closing the gap to the flower.
                go(-23.5, 46.5, 90, .75),
                new LowerRampCommand(ramp),
                new WaitCommand(450),
                go(-23.5, 50.5, 90, .75),
                new WaitCommand(1100),
                go(-23.5, 44.5, 90, .75),
                new RaiseRampCommand(ramp),
                new WaitCommand(420),
                shootAfterNorthFlower(),

                go(-42.5, -23.4, 180, 1.5),
                new LowerRampCommand(ramp),
                new WaitCommand(450),
                go(-49.7, -23.4, 180, .4),
                new WaitCommand(1100),
                go(-42.5, -23.4, 180, 1.5),
                new RaiseRampCommand(ramp),
                // The flower standoff is too close to the south hive for a clean shot.
                go(-46, -47, 180, .75),
                new WaitCommand(150),
                new ShootCommandGroup(intake, transfer, shooter, 1600),
                // The return stays west of the hive frame.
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

    private SequentialCommandGroup collectTileLinePollen() {
        return new SequentialCommandGroup(

                go(-48, 52, 90, .5),
                new WaitCommand(550),
                go(-48, 59, 90, .5),
                new WaitCommand(650),
                // Shoot from the end of the row before driving to the flower.
                new ShootCommandGroup(intake, transfer, shooter, 1550)
        );
    }

    private SequentialCommandGroup shootAfterNorthFlower() {
        return new SequentialCommandGroup(
                go(-42, 30, 90, 1.5),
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
