package org.firstinspires.ftc.teamcode.subsystems.flowerRamp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Config
@TeleOp
public class FlowerRampTest extends LinearOpMode{
    public static double rampPos = 0.5;

    public void runOpMode() throws InterruptedException {
        FlowerRampSubsystem rampSpool = new FlowerRampSubsystem(hardwareMap);

        waitForStart();
        while (opModeIsActive()) {
            telemetry.addData("spool position", rampSpool.getPos());

            rampSpool.setPos(rampPos);
            telemetry.update();
        }
    }
}