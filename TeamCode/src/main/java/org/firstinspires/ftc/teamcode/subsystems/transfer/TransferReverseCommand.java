package org.firstinspires.ftc.teamcode.subsystems.transfer;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;

public class TransferReverseCommand extends CommandBase {
    TransferSubsystem transfer;
    public TransferReverseCommand(TransferSubsystem transfer){
        this.transfer = transfer;
        addRequirements(transfer);
    }
    @Override
    public void initialize(){
        transfer.reject();
    }
    @Override
    public boolean isFinished(){
        return true;
    }
}