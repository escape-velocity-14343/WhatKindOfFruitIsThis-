package org.firstinspires.ftc.teamcode;

import static dev.nextftc.units.Units.Degrees;
import static dev.nextftc.units.Units.RotationsPerMinute;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.message.redux.ReceiveGamepadState;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.button.Trigger;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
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
import org.firstinspires.ftc.teamcode.subsystems.commandGroups.DefaultAutoShootCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.commandGroups.IntakeCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.commandGroups.NectarModeCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.commandGroups.PollenModeCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.commandGroups.RejectCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.commandGroups.ShootCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.drive.DefaultDriveCommand;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.FlowerRampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.RampToggleCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeMaxCommand;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointRelocalize;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterReadyToggleCommand;
import org.firstinspires.ftc.teamcode.subsystems.shooter.rail.RailPollenCommand;
import org.firstinspires.ftc.teamcode.subsystems.shooter.turret.TurretLock;
import org.firstinspires.ftc.teamcode.subsystems.shooter.turret.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.turret.TurretUnlock;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferSubsystem;
//import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.rail.RailSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionSubsystem;

import java.util.List;


@Config
@TeleOp(name = "TeleOp")
public class CompetitionTeleOp extends Robot {
    public static boolean readyToShoot = false;
    public static double autoshootYThresholdMultiplier = 1;
    public static double autoshootMinDistance = 10.0;

    public static double nectarTurretOffset = 7;



    @Override
    public void runOpMode() throws InterruptedException {
        GamepadEx controller = new GamepadEx(gamepad1);
        GamepadEx operator = new GamepadEx(gamepad2);
        initialize();

        shooter.turret.man_lock = false;
        ShooterSubsystem.isAuton = false;
        shooter.setPollenSupplier(rail::getIsPollen);

        //ramp
        controller.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whenPressed(new RampToggleCommandGroup(ramp));

        //pollen and nectar mode
        controller.getGamepadButton(GamepadKeys.Button.A).whenPressed(new PollenModeCommandGroup(rail, transfer));
        operator.getGamepadButton(GamepadKeys.Button.A).whenPressed(new PollenModeCommandGroup(rail, transfer));
        controller.getGamepadButton(GamepadKeys.Button.B).whenPressed(new NectarModeCommandGroup(rail, transfer));
        operator.getGamepadButton(GamepadKeys.Button.B).whenPressed(new NectarModeCommandGroup(rail, transfer));

        //intake reverse
        controller.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenPressed(new RejectCommandGroup(intake, transfer)).whenReleased(new IntakeCommandGroup(intake, transfer));

        //intake max
        new Trigger(()->gamepad1.left_trigger > 0.5).whileActiveOnce(new IntakeMaxCommand(intake)).whenInactive(new IntakeCommandGroup(intake, transfer));

        //shoot
        new Trigger(()->gamepad1.right_trigger > 0.5).whileActiveContinuous(new ShootCommandGroup(intake, transfer, shooter)).whenInactive(new DefaultAutoShootCommandGroup(intake, transfer, shooter, () -> isShooterReady));
        operator.getGamepadButton(GamepadKeys.Button.X).whenPressed(new ShooterReadyToggleCommand());

        //re-localize
        new Trigger(()->gamepad1.options && gamepad1.dpad_down).whileActiveOnce(new PinpointRelocalize(pinpoint));

        //drive
        drive.setDefaultCommand(new DefaultDriveCommand(
                () -> -gamepad1.left_stick_x,
                () -> gamepad1.left_stick_y,
                () -> gamepad1.right_stick_x,
                () -> pinpoint.getHeading().getRadians(),
                drive
        ));

        //turret lock
        new Trigger(() -> gamepad2.left_trigger > 0.75 && gamepad2.right_trigger > 0.75).whileActiveOnce(new TurretLock(shooter)).whileActiveOnce(new InstantCommand(()->gamepad1.rumble(250)));
        new Trigger(() -> gamepad2.left_bumper && gamepad2.right_bumper).whileActiveOnce(new TurretUnlock(shooter)).whileActiveOnce(new InstantCommand(()->gamepad1.rumble(250)));



        waitForStart();
        while (opModeIsActive()) {
            boolean shootReady = Math.abs(pinpoint.getPose().getY()) > Math.abs(pinpoint.getPose().getX()) * 1.8 + 2;
            telemetry.addData("autoShooting", shootReady);
            shooter.update(pinpoint.getPose(), pinpoint.getVelocityBetter());
            telemetry.addData("redHiveState", vision.aprilTag.redHiveState);
            telemetry.addData("blueHiveState", vision.aprilTag.blueHiveState);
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