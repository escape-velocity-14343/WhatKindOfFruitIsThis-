package org.firstinspires.ftc.teamcode.subsystems.flowerRamp;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class FlowerRampSubsystem extends SubsystemBase {
    private Servo spoolServo;

    public static double raisedPos = 0.1;
    public static double loweredPos = 0.48;

    public enum RampState {
        RAISED,
        LOWERED,
        UNKOWN
    }

    private RampState state = RampState.UNKOWN;

    public FlowerRampSubsystem(HardwareMap hardwareMap) {
        spoolServo = hardwareMap.get(Servo.class, "flowerServo");
    }

    public void lower() {
        spoolServo.setPosition(loweredPos);
        state = RampState.LOWERED;
    }
    public void raise() {
        spoolServo.setPosition(raisedPos);
        state = RampState.RAISED;
    }

    public double getPos() {
        return spoolServo.getPosition();
    }
    public void setPos(double position) {
        spoolServo.setPosition(position);
    }
}