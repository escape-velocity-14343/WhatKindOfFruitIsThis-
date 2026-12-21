package org.firstinspires.ftc.teamcode.subsystems.transfer;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;

public class TransferOnCommand extends CommandBase {
    TransferSubsystem transferSubsystem;
    IntakeSubsystem intakeSubsystem;
    public TransferOnCommand(TransferSubsystem transfer){
        this.transferSubsystem = transfer;
        addRequirements(transfer);
    }
    @Override
    public void initialize(){
        transferSubsystem.transfer();
    }
    @Override
    public boolean isFinished(){return true;}
}
