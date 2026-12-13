package org.firstinspires.ftc.teamcode.subsystems.flowerRamp;

import com.arcrobotics.ftclib.command.CommandBase;

public class RaiseRampCommand extends CommandBase {
    FlowerRampSubsystem flowerRampSubsystem;

    public RaiseRampCommand(FlowerRampSubsystem rampSpool) {
        this.flowerRampSubsystem = rampSpool;

        addRequirements(rampSpool);
    }

    @Override
    public void initialize() {
        flowerRampSubsystem.raise();
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}