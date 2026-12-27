package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.button.Trigger;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

//import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
//import org.firstinspires.ftc.teamcode.subsystems.vision.VisionSubsystem;

import org.firstinspires.ftc.teamcode.subsystems.commandGroups.ForceShootCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.intake.DefaultIntakeOnCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeOnCommand;
import org.firstinspires.ftc.teamcode.subsystems.robot.Robot;
import org.firstinspires.ftc.teamcode.subsystems.commandGroups.DefaultAutoShootCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.commandGroups.IntakeCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.commandGroups.NectarModeCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.commandGroups.PollenModeCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.commandGroups.RejectCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.commandGroups.ShootCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.drive.DefaultDriveCommand;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.RampToggleCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeMaxCommand;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointRelocalize;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterReadyToggleCommand;
import org.firstinspires.ftc.teamcode.subsystems.shooter.turret.TurretLock;
import org.firstinspires.ftc.teamcode.subsystems.shooter.turret.TurretUnlock;
//import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferOnCommand;


@Config
@TeleOp(name = "TeleOp")
public class CompetitionTeleOp extends Robot {
    // Set before INIT to compare timings with one bulk snapshot for both flywheel reads.
    public static boolean disableControlHubBulkCaching = true;
    public static boolean readyToShoot = false;
    public static double autoshootYThresholdMultiplier = 1;
    public static double autoshootMinDistance = 10.0;

    public static double nectarTurretOffset = 7;



    @Override
    public void runOpMode() throws InterruptedException {
        GamepadEx controller = new GamepadEx(gamepad1);
        GamepadEx operator = new GamepadEx(gamepad2);
        initialize();
        for (LynxModule hub : hubs) {
            // Both hubs can share the embedded serial number. Only the Control Hub is the parent.
            if (disableControlHubBulkCaching && hub.isParent() && hub.getSerialNumber().isEmbedded()) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.OFF);
            }
        }

        shooter.turret.man_lock = false;
        ShooterSubsystem.isAuton = false;
        shooter.setPollenSupplier(rail::getIsPollen);

        //intake
        intake.setDefaultCommand(new DefaultIntakeOnCommand(
                intake,
                transfer
        ));

        //ramp
        controller.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whenPressed(new RampToggleCommandGroup(ramp));

        //pollen and nectar mode
        controller.getGamepadButton(GamepadKeys.Button.A).whenPressed(new PollenModeCommandGroup(rail, transfer));
        operator.getGamepadButton(GamepadKeys.Button.A).whenPressed(new PollenModeCommandGroup(rail, transfer));
        controller.getGamepadButton(GamepadKeys.Button.B).whenPressed(new NectarModeCommandGroup(rail, transfer));
        operator.getGamepadButton(GamepadKeys.Button.B).whenPressed(new NectarModeCommandGroup(rail, transfer));

        //intake reverse
        new Trigger(()->gamepad1.left_bumper).whileActiveContinuous(new RejectCommandGroup(intake, transfer));

        //force shoot
        new Trigger(()->gamepad1.left_trigger > 0.5).whileActiveContinuous(new ForceShootCommandGroup(intake, transfer)).whenInactive(new DefaultAutoShootCommandGroup(intake, transfer, shooter, () -> isShooterReady, () -> pinpoint.getPose().getX(), () -> pinpoint.getPose().getY()));
        //shoot
        new Trigger(()->gamepad1.right_trigger > 0.5).whileActiveContinuous(new ShootCommandGroup(intake, transfer, shooter)).whenInactive(new DefaultAutoShootCommandGroup(intake, transfer, shooter, () -> isShooterReady, () -> pinpoint.getPose().getX(), () -> pinpoint.getPose().getY()));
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
        long nextTimingReport = System.nanoTime();
        double peakSchedulerMs = 0;
        double peakAimingMs = 0;
        while (opModeIsActive()) {
            update();
            long aimStart = System.nanoTime();
            shooter.update(pinpoint.getPose(), pinpoint.getVelocityBetter());
            long aimEnd = System.nanoTime();
            peakSchedulerMs = Math.max(peakSchedulerMs, schedulerMs);
            peakAimingMs = Math.max(peakAimingMs, (aimEnd - aimStart) / 1_000_000.0);
            // Report recent peaks at 4 Hz so short stalls remain visible between telemetry sends.
            if (aimEnd >= nextTimingReport) {
                telemetry.addData("Scheduler peak ms", peakSchedulerMs);
                telemetry.addData("Aiming peak ms", peakAimingMs);
                peakSchedulerMs = 0;
                peakAimingMs = 0;
                nextTimingReport = aimEnd + 250_000_000L;
            }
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