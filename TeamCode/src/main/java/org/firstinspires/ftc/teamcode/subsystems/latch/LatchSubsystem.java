package org.firstinspires.ftc.teamcode.subsystems.latch;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class LatchSubsystem extends SubsystemBase {
    public static double latchClosePos = 0.25;
    public static double latchOpenPos = 0.05;
    Servo latchServo;

    public LatchSubsystem(HardwareMap hwMap){
        latchServo = hwMap.get(Servo.class, "latch");
    }
    public void closeLatch(){
        latchServo.setPosition(latchClosePos);
    }
    public void openLatch(){
        latchServo.setPosition(latchOpenPos);
    }
    public double getPos(){
        return latchServo.getPosition();
    }

    public void setPos(double pos){
        latchServo.setPosition(pos);
    }
}
