package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;

public final class IntakeSubsystem extends SubsystemBase {
    private final ducksim.Robot sim;
    public IntakeSubsystem(HardwareMap hardware) { sim = hardware.simulator(); }
    public void setPower(double power) { sim.intake(power > 0); }
}
