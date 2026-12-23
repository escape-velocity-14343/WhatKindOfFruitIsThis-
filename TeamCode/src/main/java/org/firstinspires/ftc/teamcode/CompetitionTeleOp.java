package org.firstinspires.ftc.teamcode;

import static dev.nextftc.units.Units.Degrees;
import static dev.nextftc.units.Units.RotationsPerMinute;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.arcrobotics.ftclib.geometry.Translation2d;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

//import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
//import org.firstinspires.ftc.teamcode.subsystems.vision.VisionSubsystem;

import gay.zharel.fateweaver.telemetry.Fate;

import org.firstinspires.ftc.teamcode.subsystems.PositionConstants;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.FlowerRampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.turret.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferSubsystem;
//import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.rail.RailSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionSubsystem;

import java.util.List;


@Config
@TeleOp(name = "TeleOp")
public class CompetitionTeleOp extends LinearOpMode {
    public static double shooterVelocity = 6000.0;
    public static double intakePhasePeriodSeconds = -100;
    public static double intakePhaseSeconds = 10;
    boolean isDown = false;
    boolean lastX = false;
    boolean lastY = false;
    public static boolean readyToShoot = false;
    public static double autoshootYThresholdMultiplier = 1;
    public static double autoshootMinDistance = 10.0;
    public static boolean isPollen = true;

    //public static double flywheelVelocity = 3000;

    public static double nectarTurretOffset = 7;

    public static String team = "RED";

    @Override
    public void runOpMode() throws InterruptedException {
        ShooterSubsystem.isAuton = false;
        CommandScheduler.getInstance().reset();
        telemetry = new MultipleTelemetry(FtcDashboard.getInstance().getTelemetry(), telemetry);

        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        RailSubsystem rail = new RailSubsystem(hardwareMap);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, rail::getIsPollen);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap, telemetry);
        shooter.setPollenSupplier(rail::getIsPollen);
        PinpointSubsystem pinpoint = new PinpointSubsystem(hardwareMap);
        FlowerRampSubsystem spool = new FlowerRampSubsystem(hardwareMap);
        //ColorSensorSubsystem colorSensor = new ColorSensorSubsystem(hardwareMap);
        //VisionSubsystem vision = new VisionSubsystem(hardwareMap, pinpoint, telemetry, team, shooter.turret);

        MecanumDriveSubsystem drive = new MecanumDriveSubsystem(hardwareMap, () -> pinpoint.getHeading().getRadians());
        IMU.Parameters params = new IMU.Parameters(new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD, RevHubOrientationOnRobot.UsbFacingDirection.LEFT));
        IMU imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(params);

        //pinpoint.reset(); // QWC
        //spool.raise();
        rail.pollen();
        transfer.pollen();
        spool.raise();
        boolean lastA = false;
        CommandScheduler.getInstance().cancelAll();
        waitForStart();
        spool.raise();
        ElapsedTime loopTime = new ElapsedTime();
        ElapsedTime colorSensorTime = new ElapsedTime();
        ElapsedTime intakePhaseTimer = new ElapsedTime();
        int loops = 0;
        long initialTime = System.currentTimeMillis();
        while (opModeIsActive()) {
            //shooter.flywheel.setTargetVelocity(RotationsPerMinute.of(shooterVelocity));

            Translation2d differenceBetweenPoses = PositionConstants.getGoalPose().getTranslation().minus(pinpoint.getPose().getTranslation());
            //double angleToGoal = (Math.toDegrees(Math.atan2(differenceBetweenPoses.getY(), differenceBetweenPoses.getX())));
            boolean shootReady = Math.abs(pinpoint.getPose().getY()) > Math.abs(pinpoint.getPose().getX()) * 1.8 + 2;
            //pinpoint.getPose().getTranslation().getDistance()
            telemetry.addData("angle", shootReady);
            telemetry.addData("turret angle", shooter.state.turretAngle.into(Degrees));
            telemetry.addData("readyToShoot", readyToShoot);

            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }
            PositionConstants.rightGoalIsUp = !(pinpoint.getTranslation().getY() > 5);
            telemetry.addData("goal pos", PositionConstants.rightGoalIsUp);
            //CommandScheduler.
            //CommandScheduler.getInstance().run();
            //shooter.turret.setDegrees(turretAngle);
            //telemetry.addData("Turret Angle", turretAngle);
            telemetry.addData("turretangle", shooter.state.turretAngle.into(Degrees));
            telemetry.addData("Shooter RPM", shooter.flywheel.getCurrentVelocity()
                    .into(RotationsPerMinute));
            telemetry.addData("Shooter Target RPM", shooter.flywheel.getCurrentTargetVelocity().into(RotationsPerMinute));
            pinpoint.periodic();
            drive.driveFC(-gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x, pinpoint.getHeading().getRadians());
            //if (gamepad1.x){
            //    hood.max();
            //}
            //if(gamepad1.y){hood.min();
            //shooter.flywheel.setTargetVelocity(RotationsPerMinute.of(shooterVelocity));
            //            hood.max();

            if (gamepad1.rightBumperWasReleased()) {
                if (spool.state == FlowerRampSubsystem.RampState.RAISED) {
                    spool.lower();
                }
                else {
                    spool.raise();
                }
            }

            if (gamepad2.left_trigger > 0.75) {
                if (gamepad2.right_trigger > 0.75 ){
                    shooter.turret.man_lock = true;
                }
            } else if (gamepad2.left_bumper && gamepad2.right_bumper) {
                shooter.turret.man_lock = false;
            }

            if (gamepad2.a || gamepad1.a){
                isPollen = true;
                rail.pollen();
                transfer.pollen();
            }
            if (gamepad2.b || gamepad1.b){
                isPollen = false;
                rail.nectar();
                transfer.nectar();
            }

            //if (gamepad2.rightTriggerWasReleased()){
            //    readyToShoot = !readyToShoot;
            //}

            //if (colorSensor.proximityDetected()){
            //    telemetry.addLine("proximity detected");
            //    telemetry.addData("hue is:", colorSensor.getHsv());
            //    if (colorSensor.yellowDetected()){
            //        telemetry.addLine("yellow detected");
            //        rail.pollen();
            //    } else {
            //        telemetry.addLine("yellow not detected");
            //        rail.nectar();
            //        colorSensorTime.reset();
            //    }
            //} else if (colorSensorTime.milliseconds() > 5000) {
            //    rail.pollen();
            //}

            //rail.pollen();
            //telemetry.addData("TEST turretAngle", shooter.state.turretAngle.into(Degrees));
            //telemetry.addData("TEST right trigger value", gamepad1.right_trigger);

            if (gamepad1.left_bumper) {
                intake.setPower(-0.5);
                transfer.reject();
            }

            else if (gamepad1.right_trigger > 0.5) { //||
                //(shootReady
                //&& readyToShoot
                //&& shooter.state.turretAngle.into(Degrees) < 160
                //&& shooter.state.turretAngle.into(Degrees) > -160) {
                intake.setPower(intakePhaseTimer.seconds() > intakePhaseSeconds ? 0 : 1);
                if (intakePhaseTimer.seconds() > intakePhaseSeconds + intakePhasePeriodSeconds) {
                    intakePhaseTimer.reset();
                }

                //shooter.update(pinpoint.getPose(), pinpoint.getVelocityBetter());
                transfer.transfer();
                if (Math.abs(shooter.flywheel.getCurrentVelocity().into(RotationsPerMinute) - shooter.flywheel.getCurrentTargetVelocity().into(RotationsPerMinute)) < 280){
                    transfer.transfer();
                    /*
                    if (isPollen){
                        rail.pollen();
                        transfer.pollen();
                    } else{
                        rail.nectar();
                        transfer.nectar();
                    }s
                    */

                    telemetry.addData("transfer", "ok");

                }
                else {
                    //transfer.off();
                }
            }
            else if (gamepad1.left_trigger > 0.5) {
                intake.setPower(1);
                transfer.off();

            }
            else {
                telemetry.addData("transfer", "not ok");
                intake.on();
                transfer.off();
                //rail.pollen();
                //transfer.nectar();
            }
            if (gamepad1.options) {
                imu.resetYaw();
                pinpoint.resetIMU();
                if (gamepad1.dpad_down){
                    pinpoint.setPose(new Pose2d(-64.5, -61.1, Rotation2d.fromDegrees(0)));
                }
            }

            /*
            if (gamepad2.dpadLeftWasPressed()) {
                TurretSubsystem.offsetDegreesStatic += 3;
            } else if (gamepad2.dpadRightWasPressed()) {
                TurretSubsystem.offsetDegreesStatic -= 3;
            }

            if (gamepad2.dpadUpWasPressed()) {
                ShooterSubsystem.rpmOffset += 15.0;
            } else if (gamepad2.dpadDownWasPressed()) {
                ShooterSubsystem.rpmOffset -= 15.0;
            }
            */

            //if (gamepad1.right_trigger > 0.05) {
            //    transfer.reject();
            //} else
            //            if (gamepad1.dpadLeftWasReleased()){
            ////                PositionConstants.goalX += 1;
            ////            }

            //if (gamepad1.dpadUpWasReleased()){
            //    shooterVelocity -= 50;
            //    if (shooterVelocity > 6000){
            //        shooterVelocity = 6000;
            //    }
            //} else if (gamepad1.dpadDownWasReleased()) {
            //    shooterVelocity += 50;
            //}

            //            if (gamepad1.right_bumper) {
            //                //shooter.flywheel.setTargetVelocity(RotationsPerMinute.of(shooterVelocity));
            //                //shooter.rollers.setPower(1);
            //            } else {
            //                shooter.flywheel.setTargetVelocity(RotationsPerMinute.of(0));
            //                shooter.rollers.setPower(0);
            //            }
            //            shooter.flywheel.setTargetVelocity(RotationsPerMinute.of(shooterVelocity));
            //            shooter.rollers.setPower(Throttle.of(1).into(AppliedThrottle));

            double distanceToGoal = pinpoint.getPose().getTranslation().getDistance(PositionConstants.getGoalPose().getTranslation());

            //lastA = gamepad1.a;
            //telemetry.addData("pinpoint heading", pinpoint.getHeading().getDegrees());
            telemetry.addData("pinpointX", pinpoint.getPose().getX());
            telemetry.addData("pinpointY", pinpoint.getPose().getY());
            //telemetry.addData("shooter velocity", shooter.flywheel.getCurrentVelocity().into(RotationsPerMinute));
            loops++;
            telemetry.addData("current loop ms", loopTime.milliseconds());
            telemetry.addData("running average ms", ((double)System.currentTimeMillis() - initialTime) / ((double) loops));
            Pose2d goal = PositionConstants.getGoalPose();
            telemetry.addData("goalX", goal.getX());
            telemetry.addData("goalY", goal.getY());
            telemetry.addData("goalXOffset", PositionConstants.goalXOffset);
            telemetry.addData("goalYOffset", PositionConstants.goalYOffset);
            telemetry.addData("distance to goal", distanceToGoal);
            telemetry.update();

            if (isPollen) {
                //TurretSubsystem.offsetDegrees = TurretSubsystem.offsetDegreesStatic;
            }
            else {
                //TurretSubsystem.offsetDegrees = TurretSubsystem.offsetDegreesStatic - nectarTurretOffset;
            }

            //shooter.update(pinpoint.getPose(), pinpoint.getVelocityBetter());
            telemetry.addData("shooterVelocity", shooterVelocity);
            shooter.flywheel.setTargetVelocity(RotationsPerMinute.of(shooterVelocity));

            Fate.log("Util/LoopMs", loopTime.milliseconds());
            loopTime.reset();

            //if (colorSensor.proximityDetected() && !colorSensor.yellowDetected()){
            //        rail.nectar();
            //} else {
            //    rail.pollen();
            //}

            /*
            telemetry.addData("redHiveState", vision.aprilTag.redHiveState);
            telemetry.addData("blueHiveState", vision.aprilTag.blueHiveState);
            vision.aprilTag.periodic();
            */

            shooter.flywheel.periodic();

        }
    }

}

/*
Ball type:
    Distance (inches), flywheel RPM

Pollen:
    40, 2450
    48, 2450
    56, 2500
    62, 2600

    2180
    2400


Nectar:
    30, 2500
    40, 2550
    48, 2600
    56, 2700
    62, 2750

    30, 2483.64
    40, 2520
    48, 2549.09
    56, 2578.18
    62, 2600

*/