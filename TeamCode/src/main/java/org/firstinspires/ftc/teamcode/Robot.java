package org.firstinspires.ftc.teamcode;

import static dev.nextftc.units.Units.Degrees;
import static dev.nextftc.units.Units.RotationsPerMinute;

import android.content.pm.LauncherApps;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.PositionConstants;
import org.firstinspires.ftc.teamcode.subsystems.drive.DefaultGoToPointCommand;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.FlowerRampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.rail.RailSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionSubsystem;

import java.util.List;

import gay.zharel.fateweaver.telemetry.Fate;

public abstract class Robot extends LinearOpMode {

    public ShooterSubsystem shooter;
    public RailSubsystem rail;
    public TransferSubsystem transfer;
    public IntakeSubsystem intake;
    public FlowerRampSubsystem ramp;
    public VisionSubsystem vision;
    public static Telemetry telemetry;
    public PinpointSubsystem pinpoint;
    public DefaultGoToPointCommand toPoint;
    public MecanumDriveSubsystem drive;
    public static Pose2d pose;

    public ElapsedTime timer = new ElapsedTime();
    long initialTime = System.currentTimeMillis();
    int loopTimerCounter = 0;
    double loopTime = 0;
    public List<LynxModule> hubs;
    public static boolean isShooterReady = false;

    public static Pose2d shootingPosition = new Pose2d(-15, -64, Rotation2d.fromDegrees(90));

    public void initialize(){
        CommandScheduler.getInstance().reset();
        CommandScheduler.getInstance().cancelAll();
        telemetry = new MultipleTelemetry(FtcDashboard.getInstance().getTelemetry(), telemetry);

        shooter = new ShooterSubsystem(hardwareMap, telemetry);
        rail = new RailSubsystem(hardwareMap);
        transfer = new TransferSubsystem(hardwareMap, rail::getIsPollen, telemetry);
        intake = new IntakeSubsystem(hardwareMap);
        pinpoint = new PinpointSubsystem(hardwareMap);
        ramp = new FlowerRampSubsystem(hardwareMap);
        vision = new VisionSubsystem(hardwareMap, pinpoint, telemetry, "RED", shooter.turret);
        drive = new MecanumDriveSubsystem(hardwareMap, () -> pinpoint.getHeading().getRadians());

        shooter.setPollenSupplier(rail::getIsPollen);
        ramp.raise();
        rail.pollen();
        shooter.turret.setDegrees(0);

        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        IMU.Parameters params = new IMU.Parameters(new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD, RevHubOrientationOnRobot.UsbFacingDirection.LEFT));
        IMU imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(params);
    }

    public void update(){
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        PositionConstants.rightGoalIsUp = !(pinpoint.getTranslation().getY() > 5);
        pose = pinpoint.getPose();
        CommandScheduler.getInstance().run();
        telemetry.addData("Loop Time", loopTime);
        loopTimerCounter++;
        timer.reset();

        Fate.log("Util/LoopMs", loopTime);
        telemetry.addData("running average ms", ((double)System.currentTimeMillis() - initialTime) / ((double) loopTimerCounter));

        telemetry.addData("----PINPOINT----", "");
        telemetry.addData("pinpoint X", pose.getX());
        telemetry.addData("pinpoint Y", pose.getY());
        telemetry.addData("pinpoint heading", pose.getHeading());

        telemetry.addData("----GOAL----", "");
        double distanceToGoal = pinpoint.getPose().getTranslation().getDistance(PositionConstants.getGoalPose().getTranslation());
        telemetry.addData("goalXPosition", PositionConstants.getGoalPose().getX());
        telemetry.addData("goalYPosition", PositionConstants.getGoalPose().getY());
        telemetry.addData("goalXOffset", PositionConstants.goalXOffset);
        telemetry.addData("goalYOffset", PositionConstants.goalYOffset);
        telemetry.addData("distance to goal", distanceToGoal);

        telemetry.addData("----SHOOTER----", "");
        telemetry.addData("Shooter RPM", shooter.flywheel.getCurrentVelocity().into(RotationsPerMinute));
        telemetry.addData("Shooter Target RPM", shooter.flywheel.getCurrentTargetVelocity().into(RotationsPerMinute));
        telemetry.addData("turretangle", shooter.state.turretAngle.into(Degrees));

        telemetry.update();
    }

    public void end(){
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().reset();
        vision.aprilTag.end();
    }

    public static Telemetry getTelemetry(){
        return telemetry;
    }
    public static Pose2d getPose(){
        return pose;
    }

    public void setApriltagCamExposure() {
        timer.reset();
        while(!(vision.aprilTag.isStreaming()||timer.milliseconds()>670));
        telemetry.addData("Camera has been initialized correctly: ", vision.aprilTag.waitForSetExposure(67,67));
        telemetry.update();
    }

    public void shootRightGoal(){
        shootingPosition = new Pose2d(-15, -64, Rotation2d.fromDegrees(90));
    }
    public void shootingLeftGoal(){
        shootingPosition = new Pose2d(-37, 56, Rotation2d.fromDegrees(-90));
    }
    public Pose2d getShootingPosition(){
        return shootingPosition;
    }
}
