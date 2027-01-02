package org.firstinspires.ftc.teamcode;

import static dev.nextftc.units.Units.RotationsPerMinute;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.drive.DefaultGoToPointCommand;
import org.firstinspires.ftc.teamcode.subsystems.drive.GoToPointWithDefaultCommand;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeMaxCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeOnCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.latch.LatchSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.robot.StaticValues;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.flywheel.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.rail.RailSubsystem;

import java.util.List;

import gay.zharel.fateweaver.telemetry.Fate;

import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.LowerRampCommand;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.RaiseRampCommand;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.FlowerRampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferOffCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferOnCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferSubsystem;
import org.firstinspires.ftc.vision.VisionPortal;

@Autonomous
public class Auto_RED extends LinearOpMode {
    DefaultGoToPointCommand toPoint;
    MecanumDriveSubsystem drive;
    public static double intakePhaseSeconds = 10;

    @Override
    public void runOpMode() throws InterruptedException {
        ShooterSubsystem.isAuton = false;
        CommandScheduler.getInstance().reset();
        StaticValues.rightGoalIsUp = true;
        int viewID = VisionPortal.makeMultiPortalView(2, VisionPortal.MultiPortalLayout.VERTICAL)[0];
        //ApriltagSubsystem aprilTagDetection = new ApriltagSubsystem(hardwareMap, viewID, telemetry);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap, telemetry);
        RailSubsystem rail = new RailSubsystem(hardwareMap);
        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, rail::getIsPollen, telemetry);
        PinpointSubsystem pinpoint = new PinpointSubsystem(hardwareMap);
        FlowerRampSubsystem spool = new FlowerRampSubsystem(hardwareMap);
        LatchSubsystem latch = new LatchSubsystem(hardwareMap);

        shooter.setPollenSupplier(rail::getIsPollen);
        drive = new MecanumDriveSubsystem(hardwareMap, () -> pinpoint.getHeading().getRadians());
        toPoint = new DefaultGoToPointCommand(drive, pinpoint, new Pose2d(-15, -64, Rotation2d.fromDegrees(90)));
        spool.raise();
        rail.pollen();
        transfer.pollen();
        latch.openLatch();
        shooter.turret.setDegrees(0);

        //pinpoint.setPose(new Pose2d(-15, -64, Rotation2d.fromDegrees(90)));
        pinpoint.setPose(new Pose2d(-17.2, -63.6, Rotation2d.fromDegrees(90)));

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
                        //new WaitCommand(1000),
                        //new InstantCommand(() -> intake.setPower(intakePhaseTimer.seconds() > intakePhaseSeconds ? 0 : 1)),
                        new WaitUntilCommand(() -> shooter.flywheel.getCurrentVelocity().isNear(shooter.flywheel.getCurrentTargetVelocity(), RotationsPerMinute.of(FlywheelSubsystem.toleranceRPM))),
                        new TransferOnCommand(transfer), new IntakeMaxCommand(intake),
                        //new SmartTransferCommand(shooter, transfer, intake, 2000),
                        //new TransferOnCommand(transfer, intake),
                        new WaitCommand(2000),
                        new TransferOffCommand(transfer).alongWith(
                                new InstantCommand(() -> toPoint.maxTranslationPower = 0.6)),


                        // garden
                        new GoToPointWithDefaultCommand(new Pose2d(-65, -44, Rotation2d.fromDegrees(-90)), toPoint, 3.0, 10.0),
                        new WaitCommand(500),
                        new GoToPointWithDefaultCommand(new Pose2d(-65, -66, Rotation2d.fromDegrees(-90)), toPoint, 3.0, 10.0),
                        new WaitCommand(500),

                        // traversal 1
                        new GoToPointWithDefaultCommand(new Pose2d(-62, -55, Rotation2d.fromDegrees(-90)), toPoint, 3, 10),
                        //new InstantCommand(() -> toPoint.maxTranslationPower = 1.0),
                        new GoToPointWithDefaultCommand(new Pose2d(-30, 50, Rotation2d.fromDegrees(-90)), toPoint, 1, 10),
                        new WaitCommand(2000),
                        new TransferOnCommand(transfer), new IntakeMaxCommand(intake),
                        new WaitCommand(1000),
                        new TransferOffCommand(transfer),

                        // flower
                        new GoToPointWithDefaultCommand(new Pose2d(-19, 45, Rotation2d.fromDegrees(90)), toPoint, 1, 10),
                        new LowerRampCommand(spool),
                        new WaitCommand(500),
                        new GoToPointWithDefaultCommand(new Pose2d(-19, 55, Rotation2d.fromDegrees(90)), toPoint, 1, 10.0),
                        new WaitCommand(500),
                        //new WaitCommand(3000),
                                new TransferOnCommand(transfer), new IntakeMaxCommand(intake),
                        new WaitCommand(3000),
                        new TransferOffCommand(transfer),
                        //new WaitCommand(500),

                        new GoToPointWithDefaultCommand(new Pose2d(-23, 48, Rotation2d.fromDegrees(90)), toPoint, 3, 10),
                        new RaiseRampCommand(spool),

                        //new GoToPointWithDefaultCommand(new Pose2d(-37, 56, Rotation2d.fromDegrees(-90)), toPoint),

                        new GoToPointWithDefaultCommand(new Pose2d(-42, 48, Rotation2d.fromDegrees(90)), toPoint),
                        new WaitCommand(500),
                        //new LowerRampCommand(spool),
                        new GoToPointWithDefaultCommand(new Pose2d(-42, 64, Rotation2d.fromDegrees(90)), toPoint),
                        new WaitCommand(1000),
                        //new WaitCommand(1000),
                        //new RaiseRampCommand(spool),

                        new GoToPointWithDefaultCommand(new Pose2d(-15, -55, Rotation2d.fromDegrees(90)), toPoint),
                        new WaitCommand(500),
                        //new SmartTransferCommand(shooter, transfer, intake, 2000),
                        //new TransferOnCommand(transfer, intake),
                        //new InstantCommand(() -> intake.setPower(intakePhaseTimer.seconds() > intakePhaseSeconds ? 0 : 1)),
                                new TransferOnCommand(transfer), new IntakeMaxCommand(intake),
                        new WaitCommand(2000),
                        new TransferOffCommand(transfer),
                        //new GoToPointWithDefaultCommand(new Pose2d(-61, 25, Rotation2d.fromDegrees(-90)), toPoint, 1.0, 5.0),

                        new GoToPointWithDefaultCommand(new Pose2d(-45, -25, Rotation2d.fromDegrees(90)), toPoint),
                        new LowerRampCommand(spool),
                        new GoToPointWithDefaultCommand(new Pose2d(-55, -25, Rotation2d.fromDegrees(90)), toPoint),
                        new WaitCommand(1000),
                        new GoToPointWithDefaultCommand(new Pose2d(-45, -25, Rotation2d.fromDegrees(90)), toPoint),
                        new WaitCommand(1000),
                        new RaiseRampCommand(spool),

                        new GoToPointWithDefaultCommand(new Pose2d(-15, -64, Rotation2d.fromDegrees(90)), toPoint),
                                new TransferOnCommand(transfer), new IntakeMaxCommand(intake),
                        new WaitCommand(2000),
                        new TransferOffCommand(transfer)

                ).withTimeout(28000),
                        new GoToPointWithDefaultCommand(new Pose2d(-58, 25, Rotation2d.fromDegrees(-90)), toPoint, 1.0, 5.0)
                ));

        ElapsedTime loopTime = new ElapsedTime();
        while (opModeIsActive()){
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }
            StaticValues.rightGoalIsUp = !(pinpoint.getTranslation().getY() > 5);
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
            loopTime.reset();
            telemetry.update();
        }
    }
}
