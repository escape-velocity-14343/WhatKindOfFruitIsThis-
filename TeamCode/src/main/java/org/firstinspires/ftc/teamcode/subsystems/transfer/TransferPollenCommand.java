package org.firstinspires.ftc.teamcode.subsystems.transfer;

import com.arcrobotics.ftclib.command.CommandBase;

public class TransferPollenCommand extends CommandBase {
    TransferSubsystem transfer;
    public TransferPollenCommand(TransferSubsystem transfer){
        this.transfer = transfer;
        addRequirements(transfer);
    }

    @Override
    public void initialize(){
        transfer.pollen();
    }

    @Override
    public boolean isFinished(){
        return true;
    }
}
