package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.rail.RailSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.flywheel.FlywheelBaseSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.flywheel.FlywheelSubsystem;

import java.util.List;
import java.util.Objects;

import static dev.nextftc.units.Units.RotationsPerMinute;

@Utility
@Config

public class ShooterTuner extends LinearOpMode {

    public static double flywheelPowerOrRpm = 0.0;
    public static double turretDegrees = 0.0;
    public static ShooterSubsystem.ShooterElement element = ShooterSubsystem.ShooterElement.POLLEN;
    public static boolean enableIntakeTransfer = true;
    private IntakeSubsystem intake = null;
    private TransferSubsystem transfer = null;
    public static double railPos = 0.0;

    @Override
    public void runOpMode() {
        CommandScheduler.getInstance().reset();

        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        telemetry = new MultipleTelemetry(FtcDashboard.getInstance().getTelemetry(), telemetry);

        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap, telemetry);

        RailSubsystem rail = new RailSubsystem(hardwareMap);

        //PinpointSubsystem pinpoint = new PinpointSubsystem(hardwareMap);

        //pinpoint.reset();
        //sleep(500);

        if (enableIntakeTransfer) {
            intake = new IntakeSubsystem(hardwareMap);
            transfer = new TransferSubsystem(hardwareMap, () -> element == ShooterSubsystem.ShooterElement.POLLEN);
        }

        waitForStart();

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }

            CommandScheduler.getInstance().run();

            /*
            if (FlywheelSubsystem.config.mode == FlywheelBaseSubsystem.FlywheelMode.POWER_ONLY) {
                shooter.flywheel.setPower(flywheelPowerOrRpm);
            } else {
                shooter.flywheel.setTargetVelocity(RotationsPerMinute.of(flywheelPowerOrRpm));
                telemetry.addData("flywheel", "ok");
            }
            */
            shooter.flywheel.setPower(flywheelPowerOrRpm);

            if (enableIntakeTransfer) {
                intake.on();
                transfer.transfer();
                transfer.setElement(element);
            } else if (!Objects.isNull(intake)) {
                intake.off();
                transfer.off();
            }
            shooter.turret.setDegrees(turretDegrees);
            //shooter.rail.set(element);

            /*
            if (element == ShooterSubsystem.ShooterElement.POLLEN) {
                rail.pollen();
            } else {
                rail.nectar();
            }
            */

            rail.setPos(railPos);

            telemetry.addData("Flywheel RPM", shooter.flywheel.getCurrentVelocity().into(RotationsPerMinute));
            telemetry.addData("Target Flywheel RPM", flywheelPowerOrRpm);

            //telemetry.addData("Pinpoint", pinpoint.getPose());

            shooter.flywheel.periodic();

            telemetry.update();
        }
    }

}
