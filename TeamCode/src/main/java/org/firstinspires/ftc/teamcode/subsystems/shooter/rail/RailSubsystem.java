package org.firstinspires.ftc.teamcode.subsystems.shooter.rail;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class RailSubsystem extends SubsystemBase {
    public static double railPollenPos = 0.0; //0.85;
    public static double railNectarPos = 0.7;
    private boolean isPollen = true;
    Servo railServo;
    public RailSubsystem(HardwareMap hwMap){
        railServo = hwMap.get(Servo.class, "railServo");
    }

    public void setPos(double pos){
        railServo.setPosition(pos);

    }

    public double curPos(){
        return railServo.getPosition();
    }

    public void pollen(){
        railServo.setPosition(railPollenPos);
        isPollen = true;
    }
    public void nectar(){
        railServo.setPosition(railNectarPos);
        isPollen = false;
    }

    public boolean getIsPollen() {
        return this.isPollen;
    }
}
