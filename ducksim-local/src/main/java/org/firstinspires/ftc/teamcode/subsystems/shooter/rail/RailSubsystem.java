package org.firstinspires.ftc.teamcode.subsystems.shooter.rail;

import com.qualcomm.robotcore.hardware.HardwareMap;

public final class RailSubsystem {
    private boolean pollen = true;
    public RailSubsystem(HardwareMap hardware) {}
    public void pollen() { pollen = true; }
    public boolean getIsPollen() { return pollen; }
}
