package org.firstinspires.ftc.teamcode.subsystems.shooter.rail;

import com.arcrobotics.ftclib.command.CommandBase;
import com.qualcomm.robotcore.robocol.Command;

public class RailPollenCommand extends CommandBase {
    RailSubsystem rail;

    public RailPollenCommand(RailSubsystem rail){
        this.rail = rail;
        addRequirements(rail);
    }

    @Override
    public void initialize(){
        rail.pollen();
    }

    @Override
    public boolean isFinished(){
        return true;
    }
}
