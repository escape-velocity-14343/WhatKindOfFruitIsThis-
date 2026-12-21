package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.arcrobotics.ftclib.command.CommandBase;

public class IntakeOffCommand extends CommandBase {
    IntakeSubsystem intakeSubsystem;
    public IntakeOffCommand(IntakeSubsystem intake){
        this.intakeSubsystem = intake;
        addRequirements(intake);
    }
    @Override
    public void initialize(){
        intakeSubsystem.off();
    }
    @Override
    public boolean isFinished(){
        return true;
    }
}