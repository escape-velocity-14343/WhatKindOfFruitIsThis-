package org.firstinspires.ftc.teamcode.subsystems.flowerRamp;

import com.arcrobotics.ftclib.command.SubsystemBase;
import ducksim.Robot;
import com.qualcomm.robotcore.hardware.HardwareMap;
public final class FlowerRampSubsystem extends SubsystemBase {
    private final Robot sim;
    public FlowerRampSubsystem(Robot sim) { this.sim = sim; }
    public FlowerRampSubsystem(HardwareMap hardware) { this(hardware.simulator()); }
    public void lower() { sim.setFlowerRampLowered(true); sim.telemetry("Ramp", "Lower commanded"); }
    public void raise() { sim.setFlowerRampLowered(false); sim.telemetry("Ramp", "Raise commanded"); }
}
