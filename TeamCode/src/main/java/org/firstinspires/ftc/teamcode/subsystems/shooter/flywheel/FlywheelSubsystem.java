package org.firstinspires.ftc.teamcode.subsystems.shooter.flywheel;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import gay.zharel.fastlane.VoltageCache;
import org.firstinspires.ftc.teamcode.subsystems.shooter.flywheel.FlywheelBaseSubsystem;

import java.util.function.BooleanSupplier;

@Config
public class FlywheelSubsystem extends FlywheelBaseSubsystem {
    public static FlywheelConfiguration config = new FlywheelConfiguration(
            0.0097,
            0.030,
            0.02, // 0.01
            0.00005,
            1.0 / 28.0,
            0.95,
            0.97,
            FlywheelMode.VELOCITY_CONTROL,
            //FlywheelMode.DISABLED,
            "Flywheel"
    );

    public static double toleranceRPM = 100.0;
    public FlywheelSubsystem(HardwareMap hardwareMap, BooleanSupplier isPollen) {
        super(config, isPollen,
                hardwareMap.get(DcMotorEx.class, "flywheelMotor"));

        this.flywheelMotors.get(0).setDirection(DcMotorSimple.Direction.REVERSE);

        VoltageCache.init(hardwareMap);
    }

}
