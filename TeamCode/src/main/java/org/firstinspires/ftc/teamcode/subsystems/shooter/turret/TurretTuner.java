package org.firstinspires.ftc.teamcode.subsystems.shooter.turret;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.AnalogInput;

@Utility
@Config
public class TurretTuner extends LinearOpMode{
    public static double DESIRED_DEGREES = 0.0;
    public static double DESIRED_POSITION = -1.0;

    @Override
    public void runOpMode() {
        TurretSubsystem turret = new TurretSubsystem(hardwareMap, telemetry);
//        AnalogInput encoder = hardwareMap.analogInput.get("turretEncoder");
        waitForStart();

        while (opModeIsActive()) {
            if (DESIRED_POSITION >= 0) {
                turret.setPos(DESIRED_POSITION);
            } else {
                turret.setDegrees(DESIRED_DEGREES);
            }
//            telemetry.addData("Analog Position", encoder.getVoltage());
            telemetry.addData("Turret Position", DESIRED_DEGREES);
            telemetry.update();
        }
    }
}
