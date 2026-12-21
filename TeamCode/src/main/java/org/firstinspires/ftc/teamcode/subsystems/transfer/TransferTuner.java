package org.firstinspires.ftc.teamcode.subsystems.transfer;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;

@Utility
@Config
public class TransferTuner extends LinearOpMode {

    public static double power = 0.0;
    public static ShooterSubsystem.ShooterElement element = ShooterSubsystem.ShooterElement.POLLEN;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(FtcDashboard.getInstance().getTelemetry(), telemetry);

        TransferSubsystem transfer = new TransferSubsystem(hardwareMap, () -> false, telemetry);

        waitForStart();

        while (opModeIsActive()) {

            transfer.setPower(power);
            switch (element) {
                case POLLEN -> transfer.pollen();
                case NECTAR -> transfer.nectar();
            }

            telemetry.addData("Transfer Power", power);

            telemetry.update();
        }
    }

}
