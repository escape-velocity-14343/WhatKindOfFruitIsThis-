package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.drive.DefaultGoToPointCommand;
import org.firstinspires.ftc.teamcode.subsystems.drive.PedroGoToPointCommand;
import org.firstinspires.ftc.teamcode.subsystems.drive.GoToPointWithDefaultCommand;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.robot.StaticValues;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.rail.RailSubsystem;

import java.util.List;

import gay.zharel.fateweaver.telemetry.Fate;

import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.LowerRampCommand;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.RaiseRampCommand;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.FlowerRampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferOffCommand;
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

        shooter.setPollenSupplier(rail::getIsPollen);
        drive = new MecanumDriveSubsystem(hardwareMap, () -> pinpoint.getHeading().getRadians());
        toPoint = new PedroGoToPointCommand(hardwareMap, drive, pinpoint, new Pose2d(-15, -64, Rotation2d.fromDegrees(90)));
        spool.raise();
        rail.pollen();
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
                        new WaitCommand(3000),
                        new InstantCommand(() -> transfer.setPower(1)),
                                new InstantCommand(() -> intake.setPower(1)),
                        //new SmartTransferCommand(shooter, transfer, intake, 2000),
                        //new TransferOnCommand(transfer, intake),
                        new WaitCommand(2000),
                        //        new InstantCommand(() -> transfer.setPower(-1)),
                        //        new InstantCommand(() -> intake.setPower(-1)),
                        //new WaitCommand(1000),
                        //new transfer
                        //new Transf
                        //new InstantCommand(()->transfer.transfer()).alongWith(new InstantCommand(()->intake.setPower(1))).alongWith(new WaitCommand(4000)),
                        new TransferOffCommand(transfer).alongWith(
                                new InstantCommand(() -> toPoint.maxTranslationPower = 0.6)),

                        // Clear the audience wall before turning toward the garden.
                        new GoToPointWithDefaultCommand(new Pose2d(-15, -54, Rotation2d.fromDegrees(90)), toPoint, 2, 6),
                        new GoToPointWithDefaultCommand(new Pose2d(-59, -45, Rotation2d.fromDegrees(-90)), toPoint, 2, 6),
                        new GoToPointWithDefaultCommand(new Pose2d(-62.3, -60, Rotation2d.fromDegrees(-90)), toPoint, .75, 5),
                        new WaitCommand(900),
                        // Stay west of the hive frame while crossing the field.
                        new GoToPointWithDefaultCommand(new Pose2d(-42, -49, Rotation2d.fromDegrees(-90)), toPoint, 2, 8),
                        new GoToPointWithDefaultCommand(new Pose2d(-42, 48, Rotation2d.fromDegrees(-90)), toPoint, 2, 8),

                        //new WaitCommand(500),
                        //new SmartTransferCommand(shooter, transfer, intake, 2000),
                        ////new TransferOnCommand(transfer, intake),
                        //new InstantCommand(() -> intake.setPower(intakePhaseTimer.seconds() > intakePhaseSeconds ? 0 : 1)),
                        new InstantCommand(()->intake.setPower(1)), // intakePhaseTimer.seconds() > intakePhaseSeconds ? 0 : 1)),
                        new InstantCommand(() -> transfer.setPower(1)),
                        new WaitCommand(1000),
                        new TransferOffCommand(transfer),

                        // Lower at the standoff pose and approach the flower head-on.
                        new GoToPointWithDefaultCommand(new Pose2d(-23.5, 43, Rotation2d.fromDegrees(90)), toPoint, 1.5, 6),
                        new LowerRampCommand(spool),
                        new WaitCommand(450),
                        new GoToPointWithDefaultCommand(new Pose2d(-23.5, 50.5, Rotation2d.fromDegrees(90)), toPoint, .75, 5),
                        //new WaitCommand(3000),

                        //new WaitCommand(500),
                        //new SmartTransferCommand(shooter, transfer, intake, 2000),
                        //new TransferOnCommand(transfer, intake),
                        //new InstantCommand(() -> intake.setPower(intakePhaseTimer.seconds() > intakePhaseSeconds ? 0 : 1)),
                        new InstantCommand(()->intake.setPower(1)), //intakePhaseTimer.seconds() > intakePhaseSeconds ? 0 : 1)),
                        new WaitCommand(1100),
                        //new WaitCommand(500),

                        new GoToPointWithDefaultCommand(new Pose2d(-23.5, 43, Rotation2d.fromDegrees(90)), toPoint, 1.5, 6),
                        new RaiseRampCommand(spool),
                        new WaitCommand(400),

                        //new GoToPointWithDefaultCommand(new Pose2d(-37, 56, Rotation2d.fromDegrees(-90)), toPoint),



                        new GoToPointWithDefaultCommand(new Pose2d(-42, 48, Rotation2d.fromDegrees(90)), toPoint, 2, 8),
                        new InstantCommand(() -> transfer.setPower(1)),
                        new WaitCommand(1450),
                        new TransferOffCommand(transfer),
                        //new LowerRampCommand(spool),
                        new GoToPointWithDefaultCommand(new Pose2d(-42, -31, Rotation2d.fromDegrees(90)), toPoint, 2, 8),
                        //new WaitCommand(1000),
                        //new RaiseRampCommand(spool),

                        new GoToPointWithDefaultCommand(new Pose2d(-15, -55, Rotation2d.fromDegrees(90)), toPoint),
                        new WaitCommand(500),
                        //new SmartTransferCommand(shooter, transfer, intake, 2000),
                        //new TransferOnCommand(transfer, intake),
                        //new InstantCommand(() -> intake.setPower(intakePhaseTimer.seconds() > intakePhaseSeconds ? 0 : 1)),
                        new InstantCommand(()->intake.setPower(1)), //intakePhaseTimer.seconds() > intakePhaseSeconds ? 0 : 1)),
                        new InstantCommand(() -> transfer.setPower(1)),
                        new WaitCommand(2000),
                        new TransferOffCommand(transfer),
                        //new GoToPointWithDefaultCommand(new Pose2d(-61, 25, Rotation2d.fromDegrees(-90)), toPoint, 1.0, 5.0),

                        // Face west before lowering into the west flower.
                        new GoToPointWithDefaultCommand(new Pose2d(-42.5, -23.4, Rotation2d.fromDegrees(180)), toPoint, 1.5, 6),
                        new LowerRampCommand(spool),
                        new WaitCommand(450),
                        new GoToPointWithDefaultCommand(new Pose2d(-50.5, -23.4, Rotation2d.fromDegrees(180)), toPoint, .75, 5),
                        new WaitCommand(1100),
                        new GoToPointWithDefaultCommand(new Pose2d(-42.5, -23.4, Rotation2d.fromDegrees(180)), toPoint, 1.5, 6),
                        new RaiseRampCommand(spool),
                        new WaitCommand(400),

                        // Shoot from the flower retreat so the park leg can stay in the west lane.
                        new InstantCommand(()->intake.setPower(1)), //intakePhaseTimer.seconds() > intakePhaseSeconds ? 0 : 1)),
                        new InstantCommand(() -> transfer.setPower(1)),
                        new WaitCommand(1000),
                        new TransferOffCommand(transfer),
                        // Let the deadline start the park leg even if scoring finishes early.
                        new WaitCommand(28000)

                ).withTimeout(28000),
                        new GoToPointWithDefaultCommand(new Pose2d(-61, 25, Rotation2d.fromDegrees(-90)), toPoint, 1.0, 5.0)
                ));
                        //new ConditionalCommand(
                        //        new SequentialCommandGroup(
                        //                new GoToPointWithDefaultCommand(new Pose2d(-32.3, -62.8, Rotation2d.fromDegrees(180)), toPoint, 3.0, 10.0),
                        //
                        //                new RollersOnCommand(shooter),
                        //                new WaitCommand(100),
                        //                new WaitCommand(1000),
                        //                //new SmartTransferCommand(shooter, transfer, intake, 2000),
                        ////                new TransferOnCommand(transfer, intake),
                        //                new WaitCommand(2000),
                        //                new RollersOffCommand(shooter),
                        //
                        //                new InstantCommand(() -> PositionConstants.rightGoalIsUp = aprilTagDetection.redHiveState).withTimeout(500),
                        //                new ConditionalCommand(
                        //                        new SequentialCommandGroup(
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-44.5, -24.5, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
                        //                                new LowerRampCommand(spool),
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-58.0, -23.5, Rotation2d.fromDegrees(180)), toPoint, 3.0, 10.0).withTimeout(1000),
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-44.5, -24.5, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
                        //                                new RaiseRampCommand(spool),
                        //
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-32.3, -62.8, Rotation2d.fromDegrees(180)), toPoint, 3.0, 10.0),
                        //                                new WaitCommand(1000),
                        //                                //new SmartTransferCommand(shooter, transfer, intake, 2000),
                        //                                new TransferOnCommand(transfer, intake),
                        //                                new WaitCommand(1000),
                        //                                new RollersOffCommand(shooter),
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-61, 19, Rotation2d.fromDegrees(-90)), toPoint, 1.0, 5.0)
                        //                                ),
                        //                        new SequentialCommandGroup(
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-44.5, -24.5, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
                        //                                new LowerRampCommand(spool),
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-58.0, -23.5, Rotation2d.fromDegrees(180)), toPoint, 3.0, 10.0).withTimeout(1000),
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-44.5, -24.5, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
                        //                                new RaiseRampCommand(spool),
                        //
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-45, 48.0, Rotation2d.fromDegrees(-90)), toPoint, 3.0, 10.0).withTimeout(1000),
                        //                                new RollersOnCommand(shooter),
                        //                                new WaitCommand(500),
                        //                                //new SmartTransferCommand(shooter, transfer, intake, 2000),
                        //                                new TransferOnCommand(transfer, intake),
                        //                                new WaitCommand(1000),
                        //                                new RollersOffCommand(shooter),
                        //
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-24, 48.0, Rotation2d.fromDegrees(90)), toPoint, 3.0, 5.0),
                        //                                new LowerRampCommand(spool),
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-24, 65, Rotation2d.fromDegrees(90)), toPoint, 1.0, 5.0)
                        //                                        .withTimeout(2000),
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-24, 48.0, Rotation2d.fromDegrees(90)), toPoint, 3.0, 5.0),
                        //                                new RaiseRampCommand(spool),
                        //
                        //                                new RollersOnCommand(shooter),
                        //                                new WaitCommand(500),
                        //                                //new SmartTransferCommand(shooter, transfer, intake, 2000),
                        //                                new TransferOnCommand(transfer, intake),
                        //                                new WaitCommand(1000),
                        //                                new RollersOffCommand(shooter),
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-61, 19, Rotation2d.fromDegrees(-90)), toPoint, 1.0, 5.0)
                        //
                        //                        ),
                        //                        () -> PositionConstants.rightGoalIsUp
                        //                )
                        //                ),
                        //        new SequentialCommandGroup(
                        //                new GoToPointWithDefaultCommand(new Pose2d(-44.5, -24.5, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
                        //                new GoToPointWithDefaultCommand(new Pose2d(-45, 48.0, Rotation2d.fromDegrees(-90)), toPoint, 3.0, 10.0).withTimeout(1000),
                        //                new RollersOnCommand(shooter),
                        //                new WaitCommand(500),
                        //                //new SmartTransferCommand(shooter, transfer, intake, 2000),
                        //                new TransferOnCommand(transfer, intake),
                        //                new WaitCommand(1000),
                        //                new RollersOffCommand(shooter),
                        //
                        //                new GoToPointWithDefaultCommand(new Pose2d(-24, 48.0, Rotation2d.fromDegrees(90)), toPoint, 3.0, 5.0),
                        //                new LowerRampCommand(spool),
                        //                new GoToPointWithDefaultCommand(new Pose2d(-24, 65, Rotation2d.fromDegrees(90)), toPoint, 1.0, 5.0)
                        //                        .withTimeout(2000),
                        //                new GoToPointWithDefaultCommand(new Pose2d(-24, 48.0, Rotation2d.fromDegrees(90)), toPoint, 3.0, 5.0),
                        //                new RaiseRampCommand(spool),
                        //
                        //                new RollersOnCommand(shooter),
                        //                new WaitCommand(500),
                        //                //new SmartTransferCommand(shooter, transfer, intake, 2000),
                        //                new TransferOnCommand(transfer, intake),
                        //                new WaitCommand(1000),
                        //                new RollersOffCommand(shooter),
                        //                new WaitCommand(1000),
                        //
                        //                new InstantCommand(() -> PositionConstants.rightGoalIsUp = aprilTagDetection.redHiveState),
                        //                new ConditionalCommand(
                        //                        new SequentialCommandGroup(
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-44.5, -24.5, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
                        //                                new LowerRampCommand(spool),
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-58.0, -23.5, Rotation2d.fromDegrees(180)), toPoint, 3.0, 10.0).withTimeout(1000),
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-44.5, -24.5, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
                        //                                new RaiseRampCommand(spool),
                        //
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-32.3, -64.8, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
                        //                                new RollersOnCommand(shooter),
                        //                                new WaitCommand(500),
                        //                                //new SmartTransferCommand(shooter, transfer, intake, 2000),
                        //                                new TransferOnCommand(transfer, intake),
                        //                                new WaitCommand(1000),
                        //                                new RollersOffCommand(shooter),
                        //
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-32.3, -64.8, Rotation2d.fromDegrees(180)), toPoint, 3.0, 10.0)
                        //                                        .withTimeout(2000),
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-32.3, -64.8, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
                        //                                new RollersOnCommand(shooter),
                        //                                new WaitCommand(500),
                        //                                //new SmartTransferCommand(shooter, transfer, intake, 2000),
                        //                                new TransferOnCommand(transfer, intake),
                        //                                new WaitCommand(1000),
                        //                                new RollersOffCommand(shooter),
                        //
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-32.3, -64.8, Rotation2d.fromDegrees(180)), toPoint, 3.0, 10.0)
                        //                                        .withTimeout(2000),
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-32.3, -64.8, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
                        //                                new RollersOnCommand(shooter),
                        //                                new WaitCommand(500),
                        //                                //new SmartTransferCommand(shooter, transfer, intake, 2000),
                        //                                new TransferOnCommand(transfer, intake),
                        //                                new WaitCommand(1000),
                        //                                new RollersOffCommand(shooter),
                        //
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-44.5, -24.5, Rotation2d.fromDegrees(180)), toPoint, 3, 10),
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-61, 19, Rotation2d.fromDegrees(-90)), toPoint, 1.0, 5.0)
                        //
                        //                        ),
                        //                        new SequentialCommandGroup(
                        //                                new GoToPointWithDefaultCommand(new Pose2d(-61, 19, Rotation2d.fromDegrees(-90)), toPoint, 1.0, 5.0)
                        //                        ),
                        //                        () -> PositionConstants.rightGoalIsUp
                        //                )
                        //        ),
                        //        () -> PositionConstants.rightGoalIsUp
                        //));

                        //new InstantCommand(() -> toPoint.maxTranslationPower = 1.0),

                        //gotoshoot2




                        //flower intake 1
//                      //new LowerRampCommand(spool),
//                      //new GoToPointWithDefaultCommand(new Pose2d(-58.0, -23.5, Rotation2d.fromDegrees(180)), toPoint, 3.0, 10.0),

                        //intermediate


                        // traverse
                        //new GoToPointWithDefaultCommand(new Pose2d(-45, 48.0, Rotation2d.fromDegrees(-90)), toPoint),
//                      //new WaitCommand(500),
//                      //new RollersOnCommand(shooter),
//        new WaitCommand(500),
////                      //new SmartTransferCommand(shooter, transfer, intake, 2000),
//                      //new TransferOnCommand(transfer, intake),
//                      //new WaitCommand(1000),
//                      //new RollersOffCommand(shooter),

                        // flower intake
//                        //new GoToPointWithDefaultCommand(new Pose2d(-24, 48.0, Rotation2d.fromDegrees(90)), toPoint, 3.0, 5.0),
////                      //  new LowerRampCommand(spool),
//                        //new GoToPointWithDefaultCommand(new Pose2d(-24, 65, Rotation2d.fromDegrees(90)), toPoint, 1.0, 5.0)
//                        //        .withTimeout(2000),

                        // flower shoot
//                        //new RollersOnCommand(shooter),
//        new WaitCommand(500),
//                        //new GoToPointWithDefaultCommand(new Pose2d(-40, 40.0, Rotation2d.fromDegrees(-90)), toPoint, 3.0, 10.0),
//                        //new GoToPointWithDefaultCommand(new Pose2d(-44, 40.0, Rotation2d.fromDegrees(-170)), toPoint, 1.0, 5.0),
//                        //new SmartTransferCommand(shooter, transfer, intake, 2000),
//                        //new TransferOnCommand(transfer, intake),
//                        //new WaitCommand(1000),
//                        //new RollersOffCommand(shooter),
//                        //new RaiseRampCommand(spool),

                        // wait for nectar!
                        //new WaitCommand(5000),
                        //new InstantCommand(rail::nectar),
                        //new SmartTransferCommand(shooter, transfer, intake, 4000),

                        // park
                //        new GoToPointWithDefaultCommand(new Pose2d(-61, 19, Rotation2d.fromDegrees(-90)), toPoint, 1.0, 5.0),
                //        new InstantCommand(rail::nectar)
                //
                //)

        ElapsedTime loopTime = new ElapsedTime();
        while (opModeIsActive()){
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }
            StaticValues.rightGoalIsUp = !(pinpoint.getTranslation().getY() > 5);
            CommandScheduler.getInstance().run();
            shooter.update(pinpoint.getPose(), pinpoint.getVelocityBetter());
            // CommandScheduler.run() already updates the flywheel once per cycle.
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
