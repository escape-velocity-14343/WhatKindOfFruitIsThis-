package org.firstinspires.ftc.teamcode.subsystems.transfer;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.teamcode.subsystems.robot.Robot.Telemetry;

public final class TransferSubsystem extends SubsystemBase {
    private final ducksim.Robot sim;
    private double power;
    public TransferSubsystem(HardwareMap hardware, BooleanSupplier pollen, Telemetry telemetry) {
        sim = hardware.simulator();
    }
    public void setPower(double value) {
        power = value;
        sim.telemetry("Transfer", power > 0 ? "Feeding shooter" : "Off");
    }
    public void off() { setPower(0); }
    @Override public void periodic() { if (power > 0) sim.launchAtHive(); }
}
