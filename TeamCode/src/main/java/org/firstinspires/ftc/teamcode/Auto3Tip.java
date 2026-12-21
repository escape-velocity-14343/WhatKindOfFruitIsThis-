package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.PositionConstants;
import org.firstinspires.ftc.teamcode.subsystems.commandGroups.ShootCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.drive.DefaultGoToPointCommand;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveShortestPathCommand;
import org.firstinspires.ftc.teamcode.subsystems.drive.GoToPointWithDefaultCommand;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.FlowerRampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.LowerRampCommand;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.RaiseRampCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.rail.RailSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferOffCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.apriltag.ApriltagSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.apriltag.DefaultTipDetectionCommand;
import org.firstinspires.ftc.vision.VisionPortal;

import java.util.ArrayList;
import java.util.List;

import gay.zharel.fateweaver.telemetry.Fate;

public abstract class Auto3Tip extends Robot {
    DefaultGoToPointCommand toPoint;
    public static double intakePhaseSeconds = 10;

    public void run(boolean isRed) throws InterruptedException {
        ShooterSubsystem.isAuton = false;
        PositionConstants.rightGoalIsUp = true;
        initialize();

        pinpoint.setPose(new Pose2d(-15, -64, Rotation2d.fromDegrees(90)));
        List<Pose2d> options =  new ArrayList<>(List.of(
                new Pose2d(-59, -64, Rotation2d.fromDegrees(180)),
                new Pose2d(-53, -26, Rotation2d.fromDegrees(180)),
                new Pose2d(-25, 57.4, Rotation2d.fromDegrees(90))
                )) {
        };


        vision.aprilTag.setDefaultCommand(new DefaultTipDetectionCommand(vision));
        CommandScheduler.getInstance().schedule(
                new SequentialCommandGroup(
                        new WaitCommand(0).andThen(
                                new WaitCommand(2000).alongWith(new InstantCommand(() -> toPoint.maxTranslationPower = 0.6)),
                                new ShootCommandGroup(intake, transfer, shooter, 2000),
                                new DriveShortestPathCommand(pinpoint.getPose(),options, Robot.shootingPosition, toPoint)
                                )


                        new GoToPointWithDefaultCommand(new Pose2d(-59, -64, Rotation2d.fromDegrees(180)), toPoint, 3.0, 10.0),
                        new WaitCommand(1500),

                        new ConditionalCommand(
                                new GoToPointWithDefaultCommand(new Pose2d(-15, -64, Rotation2d.fromDegrees(90)), toPoint, 3.0, 10.0),
                                new SequentialCommandGroup(
                                        new GoToPointWithDefaultCommand(new Pose2d(-42, -22, Rotation2d.fromDegrees(-90)), toPoint, 3, 10),
                                        new GoToPointWithDefaultCommand(new Pose2d(-37, 56, Rotation2d.fromDegrees(-90)), toPoint)
                                ),
                                ()->vision.aprilTag.myHiveState),

                        new ConditionalCommand(
                                new WaitCommand(0),
                                new SequentialCommandGroup(
                                        new GoToPointWithDefaultCommand(new Pose2d(-8, -13, Rotation2d.fromDegrees(-90)), toPoint, 3.0, 10.0),
                                        new GoToPointWithDefaultCommand(new Pose2d(-6, 13, Rotation2d.fromDegrees(-90)), toPoint, 3.0, 10.0),

                                        new GoToPointWithDefaultCommand(new Pose2d(-21, 45, Rotation2d.fromDegrees(-90)), toPoint, 3, 10)
                                ),
                                ()->vision.aprilTag.myHiveState),

                        new WaitCommand(2000),
                        new InstantCommand(()->intake.setPower(1)),
                        new InstantCommand(() -> transfer.setPower(1)),
                        new WaitCommand(2000),
                        new TransferOffCommand(transfer),

                        new ConditionalCommand(
                                new SequentialCommandGroup(
                                        new GoToPointWithDefaultCommand(new Pose2d(-42, -26, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
                                        new LowerRampCommand(ramp),
                                        new WaitCommand(500),

                                        new GoToPointWithDefaultCommand(new Pose2d(-53, -26, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
                                        new WaitCommand(1000),

                                        new GoToPointWithDefaultCommand(new Pose2d(-42, -26, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
                                        new RaiseRampCommand(ramp),
                                        new WaitCommand(500),

                                        new GoToPointWithDefaultCommand(new Pose2d(-15, -64, Rotation2d.fromDegrees(180)), toPoint, 3.0, 10.0)
                                ),
                                new SequentialCommandGroup(
                                        new GoToPointWithDefaultCommand(new Pose2d
                                                (-8, -13, Rotation2d.fromDegrees(90)), toPoint, 3.0, 10.0),
                                        new GoToPointWithDefaultCommand(new Pose2d(-6, 13, Rotation2d.fromDegrees(90)), toPoint, 3.0, 10.0),
                                        new GoToPointWithDefaultCommand(new Pose2d(-21, 50, Rotation2d.fromDegrees(90)), toPoint, 3, 10),

                                        new GoToPointWithDefaultCommand(new Pose2d(-21, 55, Rotation2d.fromDegrees(90)), toPoint),
                                        new LowerRampCommand(ramp),
                                        new WaitCommand(500),

                                        new GoToPointWithDefaultCommand(new Pose2d(-21, 50, Rotation2d.fromDegrees(90)), toPoint, 3, 10)
                                        ),
                                ()->vision.aprilTag.myHiveState),

                        new WaitCommand(1500),
                        new InstantCommand(()->intake.setPower(1)),
                        new InstantCommand(() -> transfer.setPower(1)),
                        new WaitCommand(2000),
                        new TransferOffCommand(transfer)
                        )));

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
