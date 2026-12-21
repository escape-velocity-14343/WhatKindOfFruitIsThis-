package org.firstinspires.ftc.teamcode.subsystems.shooter.rail;

import com.arcrobotics.ftclib.command.CommandBase;

public class RailNectarCommand extends CommandBase {
    RailSubsystem rail;

    public RailNectarCommand(RailSubsystem rail){
        this.rail = rail;
        addRequirements(rail);
    }

    @Override
    public void initialize(){
        rail.nectar();
    }

    @Override
    public boolean isFinished(){
        return true;
    }
}