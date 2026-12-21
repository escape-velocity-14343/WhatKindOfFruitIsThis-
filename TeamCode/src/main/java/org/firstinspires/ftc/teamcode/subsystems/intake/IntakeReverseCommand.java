package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.arcrobotics.ftclib.command.CommandBase;

public class IntakeReverseCommand extends CommandBase {
    IntakeSubsystem intakeSubsystem;
    public IntakeReverseCommand(IntakeSubsystem intake){
        this.intakeSubsystem = intake;
        addRequirements(intake);
    }
    @Override
    public void initialize(){
        intakeSubsystem.reverse();
    }
    @Override
    public boolean isFinished(){
        return true;
    }
}