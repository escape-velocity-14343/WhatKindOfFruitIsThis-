package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferSubsystem;

public class IntakeMaxCommand extends CommandBase {
    IntakeSubsystem intake;
    public IntakeMaxCommand(IntakeSubsystem intake){
        this.intake = intake;
        addRequirements(intake);
    }
    @Override
    public void initialize(){
        intake.max();
    }
    @Override
    public boolean isFinished(){return true;}
}
