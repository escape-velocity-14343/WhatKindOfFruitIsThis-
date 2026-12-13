package org.firstinspires.ftc.teamcode.subsystems.flowerRamp;

import com.arcrobotics.ftclib.command.CommandBase;

public class LowerRampCommand extends CommandBase {
    FlowerRampSubsystem flowerRampSubsystem;

    public LowerRampCommand(FlowerRampSubsystem rampSpool) {
        this.flowerRampSubsystem = rampSpool;

        addRequirements(rampSpool);
    }

    @Override
    public void initialize() {
        flowerRampSubsystem.lower();
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}