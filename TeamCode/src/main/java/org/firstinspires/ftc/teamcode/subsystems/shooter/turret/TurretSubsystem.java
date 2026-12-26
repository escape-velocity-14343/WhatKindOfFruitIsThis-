package org.firstinspires.ftc.teamcode.subsystems.shooter.turret;

import android.util.Log;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Config
public class TurretSubsystem {
    private ServoImplEx turretServo1;
    private ServoImplEx turretServo2;
    private static final int MIN_PULSE_US = 812;
    private static final int MAX_PULSE_US = 2258;
    private static final long REFRESH_NS = 250_000_000L;
    private double lastPosition;
    private long lastWrite;

    public static double offsetDegreesStatic = -157; //180;

    public static double offsetDegrees = offsetDegreesStatic;

    public static double gearRatio = -20.0 / 15.0;

    public boolean man_lock = false;
    // Leave off during matches: these messages format strings and write Logcat every aim update.
    public static boolean debugLogging = false;

    public TurretSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        turretServo1 = (ServoImplEx) hardwareMap.get(Servo.class, "turret1");
        turretServo2 = (ServoImplEx) hardwareMap.get(Servo.class, "turret2");

        PwmControl.PwmRange pwmRange = new PwmControl.PwmRange(MIN_PULSE_US, MAX_PULSE_US);
        //PwmControl.PwmRange pwmRange = new PwmControl.PwmRange(500, 2500);

        turretServo1.setPwmRange(pwmRange);
        turretServo2.setPwmRange(pwmRange);
    }

    public void setPos(double position){
        if (debugLogging) Log.println(Log.INFO, "turret", "position: " + position);
        if (man_lock) {
            lastWrite = 0;
            return;
        }

        long now = System.nanoTime();
        // Lynx sends whole microseconds. Ignore changes below one pulse step.
        if (lastWrite != 0 && now - lastWrite < REFRESH_NS
                && Math.abs(position - lastPosition) < 1.0 / (MAX_PULSE_US - MIN_PULSE_US)) {
            return;
        }
        turretServo1.setPosition(position);
        turretServo2.setPosition(position);
        lastPosition = position;
        lastWrite = now;
    }

    public void setDegrees(double degrees){
        if (debugLogging) Log.println(Log.INFO, "turret", "input degrees: " + degrees);
        //double pos = (degrees + offsetDegrees)/(360.0 * gearRatio);
        double pos = (degrees + offsetDegrees) / 360.0;
        pos = pos % (1.0);
        if (pos < 0) {
            pos += 1.0;
        } else if (pos > 1.0) {
            pos -= 1.0;
        }
        setPos(pos);
    }

    public double getDegrees(){
        return turretServo1.getPosition() * 360 + offsetDegrees;
    }
}

/*
package org.firstinspires.ftc.teamcode.subsystems.shooter.turret;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
public class TurretSubsystem {
    private ServoImplEx turretServo1;
    public static double offsetDegrees = 80;
    public static double minDegrees = -360.0;
    public static double maxDegrees = 0.0;
    public static double gearRatio = -20.0 / 15.0;

    public boolean man_lock = false;

    Telemetry telemetry;

    public TurretSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        turretServo1 = (ServoImplEx) hardwareMap.get(Servo.class, "turret1");
        PwmControl.PwmRange pwmRange = new PwmControl.PwmRange(544, 2472);
        turretServo1.setPwmRange(pwmRange);

        this.telemetry = telemetry;
    }

    public void setPos(double position){
        if (!man_lock) {
            turretServo1.setPosition(position);
        }
    }

    public void setDegrees(double degrees){
        // map to in range if out of range
        if (degrees < minDegrees || degrees > maxDegrees) {
            degrees = ((degrees % (360.0)) + 360.0) % (360.0);

            // if still out of range, add and subtract 360
            if (degrees < minDegrees) {
                degrees += 360;
            } else if (degrees > maxDegrees) {
                degrees -= 360;
            }
        }

        setPos((degrees + offsetDegrees)/(360.0 * gearRatio));
        telemetry.addData("degrees being set", (degrees +
offsetDegrees)/(360.0 * gearRatio));
    }

    public double getDegrees(){
        return turretServo1.getPosition() * 360 + offsetDegrees;
    }
}
*/
