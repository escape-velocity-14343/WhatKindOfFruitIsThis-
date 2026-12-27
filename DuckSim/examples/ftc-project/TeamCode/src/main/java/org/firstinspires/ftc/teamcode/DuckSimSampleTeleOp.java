package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.teamcode.shared.DriveLogic;

/** Example hardware adapter. Configure motor names and directions for the team's robot first. */
@Disabled
@TeleOp(name = "DuckSim shared drive sample")
public final class DuckSimSampleTeleOp extends OpMode {
    private final DcMotor[] motors = new DcMotor[4];

    @Override public void init() {
        String[] names = {"frontLeft", "frontRight", "rearLeft", "rearRight"};
        for (int i = 0; i < names.length; i++) {
            motors[i] = hardwareMap.get(DcMotor.class, names[i]);
            motors[i].setDirection(i % 2 == 0 ? DcMotorSimple.Direction.FORWARD : DcMotorSimple.Direction.REVERSE);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    @Override public void loop() {
        double[] powers = DriveLogic.mecanum(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        for (int i = 0; i < motors.length; i++) motors[i].setPower(powers[i]);
    }

    @Override public void stop() {
        for (DcMotor motor : motors) if (motor != null) motor.setPower(0);
    }
}
