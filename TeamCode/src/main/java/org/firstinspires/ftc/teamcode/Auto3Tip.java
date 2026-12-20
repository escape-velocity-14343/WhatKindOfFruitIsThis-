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
import org.firstinspires.ftc.teamcode.subsystems.drive.DefaultGoToPointCommand;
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
import org.firstinspires.ftc.vision.VisionPortal;

import java.util.List;

import gay.zharel.fateweaver.telemetry.Fate;

@Autonomous
public class Auto3Tip extends LinearOpMode {
    DefaultGoToPointCommand toPoint;
    MecanumDriveSubsystem drive;
    public static double intakePhaseSeconds = 10;

    @Override
    public void runOpMode() throws InterruptedException {
        ShooterSubsystem.isAuton = false;
        CommandScheduler.getInstance().reset();
        PositionConstants.rightGoalIsUp = true;
        //int viewID = VisionPortal.makeMultiPortalView(2, VisionPortal.MultiPortalLayout.VERTICAL)[0];
        //ApriltagSubsystem aprilTagDetection = new ApriltagSubsystem(hardwareMap, viewID, telemetry);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap, telemetry);
        RailSubsystem rail = new RailSubsystem(hardwareMap);
        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, rail::getIsPollen);
        PinpointSubsystem pinpoint = new PinpointSubsystem(hardwareMap);
        FlowerRampSubsystem ramp = new FlowerRampSubsystem(hardwareMap);
        VisionSubsystem visionSubsystem = new VisionSubsystem(hardwareMap, pinpoint, telemetry, "RED", shooter.turret);
        //visionSubsystem.aprilTag.stopVisionStreaming();

        shooter.setPollenSupplier(rail::getIsPollen);
        drive = new MecanumDriveSubsystem(hardwareMap, () -> pinpoint.getHeading().getRadians());
        toPoint = new DefaultGoToPointCommand(drive, pinpoint, new Pose2d(-15, -64, Rotation2d.fromDegrees(90)));
        ramp.raise();
        rail.pollen();
        shooter.turret.setDegrees(0);

        pinpoint.setPose(new Pose2d(-15, -64, Rotation2d.fromDegrees(90)));

        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        ElapsedTime intakePhaseTimer = new ElapsedTime();

        waitForStart();

        CommandScheduler.getInstance().schedule(
                toPoint
        );

        CommandScheduler.getInstance().schedule(
                new SequentialCommandGroup(
                        new WaitCommand(0).andThen(
                        new WaitCommand(2000).alongWith(new InstantCommand(() -> toPoint.maxTranslationPower = 0.6)),
                        new InstantCommand(() -> transfer.setPower(1)),
                                new InstantCommand(() -> intake.setPower(1)),
                        new WaitCommand(2000),
                        new TransferOffCommand(transfer, intake),

                        new GoToPointWithDefaultCommand(new Pose2d(-59, -64, Rotation2d.fromDegrees(180)), toPoint, 3.0, 10.0),
                        new WaitCommand(1500),

                        new ConditionalCommand(
                                new GoToPointWithDefaultCommand(new Pose2d(-15, -64, Rotation2d.fromDegrees(90)), toPoint, 3.0, 10.0),
                                new SequentialCommandGroup(
                                        new GoToPointWithDefaultCommand(new Pose2d(-42, -22, Rotation2d.fromDegrees(-90)), toPoint, 3, 10),
                                        new GoToPointWithDefaultCommand(new Pose2d(-37, 56, Rotation2d.fromDegrees(-90)), toPoint)
                                ),
                                ()->visionSubsystem.aprilTag.myHiveState),

                        new ConditionalCommand(
                                new WaitCommand(0),
                                new SequentialCommandGroup(
                                        new GoToPointWithDefaultCommand(new Pose2d(-8, -13, Rotation2d.fromDegrees(-90)), toPoint, 3.0, 10.0),
                                        new GoToPointWithDefaultCommand(new Pose2d(-6, 13, Rotation2d.fromDegrees(-90)), toPoint, 3.0, 10.0),

                                        new GoToPointWithDefaultCommand(new Pose2d(-21, 45, Rotation2d.fromDegrees(-90)), toPoint, 3, 10)
                                ),
                                ()->visionSubsystem.aprilTag.myHiveState),

                        new WaitCommand(2000),
                        new InstantCommand(()->intake.setPower(1)),
                        new InstantCommand(() -> transfer.setPower(1)),
                        new WaitCommand(2000),
                        new TransferOffCommand(transfer, intake),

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
                                        new GoToPointWithDefaultCommand(new Pose2d(-8, -13, Rotation2d.fromDegrees(90)), toPoint, 3.0, 10.0),
                                        new GoToPointWithDefaultCommand(new Pose2d(-6, 13, Rotation2d.fromDegrees(90)), toPoint, 3.0, 10.0),
                                        new GoToPointWithDefaultCommand(new Pose2d(-21, 50, Rotation2d.fromDegrees(90)), toPoint, 3, 10),

                                        new GoToPointWithDefaultCommand(new Pose2d(-21, 55, Rotation2d.fromDegrees(90)), toPoint),
                                        new LowerRampCommand(ramp),
                                        new WaitCommand(500),

                                        new GoToPointWithDefaultCommand(new Pose2d(-21, 50, Rotation2d.fromDegrees(90)), toPoint, 3, 10)
                                        ),
                                ()->visionSubsystem.aprilTag.myHiveState),

                        new WaitCommand(1500),
                        new InstantCommand(()->intake.setPower(1)),
                        new InstantCommand(() -> transfer.setPower(1)),
                        new WaitCommand(2000),
                        new TransferOffCommand(transfer, intake)
                        )));

        ElapsedTime loopTime = new ElapsedTime();
        while (opModeIsActive()){
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }
            PositionConstants.rightGoalIsUp = !(pinpoint.getTranslation().getY() > 5);
            CommandScheduler.getInstance().run();
            shooter.update(pinpoint.getPose(), pinpoint.getVelocityBetter());
            shooter.flywheel.periodic();
            telemetry.addData("flywheel TARGET velocity", shooter.flywheel.getCurrentTargetVelocity());
            telemetry.addData("flywheel REAL velocity", shooter.flywheel.getCurrentVelocity());

            Pose2d pose = pinpoint.getPose();
            telemetry.addData("pinpoint X", pose.getX());
            telemetry.addData("pinpoint Y", pose.getY());

            telemetry.addData("auto offset", ShooterConstants.autoOffset);
            Fate.log("Util/LoopMs", loopTime.milliseconds());

            telemetry.addData("hive state", visionSubsystem.aprilTag.redHiveState);
            visionSubsystem.aprilTag.periodic();
            loopTime.reset();
            telemetry.update();
        }
    }
}
