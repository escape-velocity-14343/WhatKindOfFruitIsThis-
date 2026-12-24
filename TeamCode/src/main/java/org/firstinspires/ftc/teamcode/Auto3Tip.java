package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.LogCatCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;

import org.firstinspires.ftc.teamcode.subsystems.robot.Robot;
import org.firstinspires.ftc.teamcode.subsystems.robot.StaticValues;
import org.firstinspires.ftc.teamcode.subsystems.commandGroups.ShootCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.drive.DefaultGoToPointCommand;
import org.firstinspires.ftc.teamcode.subsystems.drive.CalcShortestPathCommand;
import org.firstinspires.ftc.teamcode.subsystems.drive.GoToPointWithDefaultCommand;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.LowerRampCommand;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.RaiseRampCommand;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.apriltag.DefaultTipDetectionCommand;

import java.util.ArrayList;
import java.util.List;

public abstract class Auto3Tip extends Robot {
    public static double intakePhaseSeconds = 10;

    public void run(boolean isRed) throws InterruptedException {
        ShooterSubsystem.isAuton = false;
        StaticValues.rightGoalIsUp = true;
        initialize();

        pinpoint.setPose(new Pose2d(-15, -64, Rotation2d.fromDegrees(90)));
        List<Pose2d> options =  new ArrayList<>(List.of(
                new Pose2d(-59, -64, Rotation2d.fromDegrees(180)), //garden
                new Pose2d(-25, 57.4, Rotation2d.fromDegrees(90)), //flower close
                new Pose2d(-53, -26, Rotation2d.fromDegrees(180)) //flower on left hive
                ));
        List<Pose2d> middles = new ArrayList<>(List.of(
                new Pose2d(0, 0, Rotation2d.fromDegrees(90)),
                new Pose2d(-25, 48, Rotation2d.fromDegrees(90)),
                new Pose2d(-45, -25, Rotation2d.fromDegrees(90))
        ));
        toPoint = new DefaultGoToPointCommand(drive, pinpoint, new Pose2d(-15, -64, Rotation2d.fromDegrees(90)));
        pinpoint.setPose(new Pose2d(-17.2, -63.6, Rotation2d.fromDegrees(90)));
        drive.setDefaultCommand(toPoint);


        vision.setDefaultCommand(new DefaultTipDetectionCommand(vision));
        CommandScheduler.getInstance().schedule(
                new SequentialCommandGroup(
                        new WaitCommand(0).andThen(
                                new ShootCommandGroup(intake, transfer, shooter, 2000).alongWith(new InstantCommand(() -> toPoint.maxTranslationPower = 0.6)),

                                new CalcShortestPathCommand(pinpoint.getPose(),options, middles, StaticValues.getShootingPosition(), toPoint, ramp),
                                new ConditionalCommand(
                                        new SequentialCommandGroup(
                                                new GoToPointWithDefaultCommand(middles, StaticValues::getIntakeIndex, toPoint),
                                                new WaitCommand(500),
                                                new LowerRampCommand(ramp),
                                                new GoToPointWithDefaultCommand(options, StaticValues::getIntakeIndex, toPoint),
                                                new WaitCommand(1000),
                                                new GoToPointWithDefaultCommand(middles, StaticValues::getIntakeIndex, toPoint),
                                                new WaitCommand(500),
                                                new RaiseRampCommand(ramp)
                                        ),
                                        new SequentialCommandGroup(
                                                new GoToPointWithDefaultCommand(options, StaticValues::getIntakeIndex, toPoint),
                                                new WaitCommand(1000)
                                        ),
                                        () -> StaticValues.getIntakeIndex() == 1 | StaticValues.getIntakeIndex() == 2
                                ),
                                new GoToPointWithDefaultCommand(StaticValues.getShootingPosition(), toPoint),
                                new ShootCommandGroup(intake, transfer, shooter, 2000),

                                new CalcShortestPathCommand(pinpoint.getPose(),options, middles, StaticValues.getShootingPosition(), toPoint, ramp),
                                new ConditionalCommand(
                                        new SequentialCommandGroup(
                                                new GoToPointWithDefaultCommand(middles, StaticValues::getIntakeIndex, toPoint),
                                                new WaitCommand(500),
                                                new LowerRampCommand(ramp),
                                                new GoToPointWithDefaultCommand(options, StaticValues::getIntakeIndex, toPoint),
                                                new WaitCommand(1000),
                                                new GoToPointWithDefaultCommand(middles, StaticValues::getIntakeIndex, toPoint),
                                                new WaitCommand(500),
                                                new RaiseRampCommand(ramp)
                                        ),
                                        new SequentialCommandGroup(
                                                new GoToPointWithDefaultCommand(options, StaticValues::getIntakeIndex, toPoint),
                                                new WaitCommand(1000)
                                        ),
                                        () -> StaticValues.getIntakeIndex() == 1 | StaticValues.getIntakeIndex() == 2
                                ),
                                new GoToPointWithDefaultCommand(StaticValues.getShootingPosition(), toPoint),
                                new ShootCommandGroup(intake, transfer, shooter, 2000),

                                new CalcShortestPathCommand(pinpoint.getPose(),options, middles, StaticValues.getShootingPosition(), toPoint, ramp),
                                new ConditionalCommand(
                                        new SequentialCommandGroup(
                                                new GoToPointWithDefaultCommand(middles, StaticValues::getIntakeIndex, toPoint),
                                                new WaitCommand(500),
                                                new LowerRampCommand(ramp),
                                                new GoToPointWithDefaultCommand(options, StaticValues::getIntakeIndex, toPoint),
                                                new WaitCommand(1000),
                                                new GoToPointWithDefaultCommand(middles, StaticValues::getIntakeIndex, toPoint),
                                                new WaitCommand(500),
                                                new RaiseRampCommand(ramp)
                                        ),
                                        new SequentialCommandGroup(
                                                new GoToPointWithDefaultCommand(options, StaticValues::getIntakeIndex, toPoint),
                                                new WaitCommand(1000)
                                        ),
                                        () -> StaticValues.getIntakeIndex() == 1 | StaticValues.getIntakeIndex() == 2
                                ),
                                new GoToPointWithDefaultCommand(StaticValues.getShootingPosition(), toPoint),
                                new ShootCommandGroup(intake, transfer, shooter, 2000)
//
//
//
//
//                        new GoToPointWithDefaultCommand(new Pose2d(-59, -64, Rotation2d.fromDegrees(180)), toPoint, 3.0, 10.0),
//                        new WaitCommand(1500),
//
//                        new ConditionalCommand(
//                                new GoToPointWithDefaultCommand(new Pose2d(-15, -64, Rotation2d.fromDegrees(90)), toPoint, 3.0, 10.0),
//                                new SequentialCommandGroup(
//                                        new GoToPointWithDefaultCommand(new Pose2d(-42, -22, Rotation2d.fromDegrees(-90)), toPoint, 3, 10),
//                                        new GoToPointWithDefaultCommand(new Pose2d(-37, 56, Rotation2d.fromDegrees(-90)), toPoint)
//                                ),
//                                ()->vision.aprilTag.myHiveState),
//
//                        new ConditionalCommand(
//                                new WaitCommand(0),
//                                new SequentialCommandGroup(
//                                        new GoToPointWithDefaultCommand(new Pose2d(-8, -13, Rotation2d.fromDegrees(-90)), toPoint, 3.0, 10.0),
//                                        new GoToPointWithDefaultCommand(new Pose2d(-6, 13, Rotation2d.fromDegrees(-90)), toPoint, 3.0, 10.0),
//
//                                        new GoToPointWithDefaultCommand(new Pose2d(-21, 45, Rotation2d.fromDegrees(-90)), toPoint, 3, 10)
//                                ),
//                                ()->vision.aprilTag.myHiveState),
//
//                        new WaitCommand(2000),
//                        new InstantCommand(()->intake.setPower(1)),
//                        new InstantCommand(() -> transfer.setPower(1)),
//                        new WaitCommand(2000),
//                        new TransferOffCommand(transfer),
//
//                        new ConditionalCommand(
//                                new SequentialCommandGroup(
//                                        new GoToPointWithDefaultCommand(new Pose2d(-42, -26, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
//                                        new LowerRampCommand(ramp),
//                                        new WaitCommand(500),
//
//                                        new GoToPointWithDefaultCommand(new Pose2d(-53, -26, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
//                                        new WaitCommand(1000),
//
//                                        new GoToPointWithDefaultCommand(new Pose2d(-42, -26, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
//                                        new RaiseRampCommand(ramp),
//                                        new WaitCommand(500),
//
//                                        new GoToPointWithDefaultCommand(new Pose2d(-15, -64, Rotation2d.fromDegrees(180)), toPoint, 3.0, 10.0)
//                                ),
//                                new SequentialCommandGroup(
//                                        new GoToPointWithDefaultCommand(new Pose2d
//                                                (-8, -13, Rotation2d.fromDegrees(90)), toPoint, 3.0, 10.0),
//                                        new GoToPointWithDefaultCommand(new Pose2d(-6, 13, Rotation2d.fromDegrees(90)), toPoint, 3.0, 10.0),
//                                        new GoToPointWithDefaultCommand(new Pose2d(-21, 50, Rotation2d.fromDegrees(90)), toPoint, 3, 10),
//
//                                        new GoToPointWithDefaultCommand(new Pose2d(-21, 55, Rotation2d.fromDegrees(90)), toPoint),
//                                        new LowerRampCommand(ramp),
//                                        new WaitCommand(500),
//
//                                        new GoToPointWithDefaultCommand(new Pose2d(-21, 50, Rotation2d.fromDegrees(90)), toPoint, 3, 10)
//                                        ),
//                                ()->vision.aprilTag.myHiveState),
//
//                        new WaitCommand(1500),
//                        new InstantCommand(()->intake.setPower(1)),
//                        new InstantCommand(() -> transfer.setPower(1)),
//                        new WaitCommand(2000),
//                        new TransferOffCommand(transfer)
                        ).withTimeout(28000),
                        new GoToPointWithDefaultCommand(new Pose2d(-61, 25, Rotation2d.fromDegrees(-90)), toPoint, 1.0, 5.0)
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
}
