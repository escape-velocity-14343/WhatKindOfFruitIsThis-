package org.firstinspires.ftc.teamcode.subsystems.latch;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.FlowerRampSubsystem;

@Config
@Utility
public class LatchTuner extends LinearOpMode {
    public static double latchPos = 0.5;

    public void runOpMode() throws InterruptedException {
        LatchSubsystem latchServo = new LatchSubsystem(hardwareMap);

        waitForStart();
        while (opModeIsActive()) {
            telemetry.addData("latch position", latchServo.getPos());

            latchServo.setPos(latchPos);
            telemetry.update();
        }
    }
}
