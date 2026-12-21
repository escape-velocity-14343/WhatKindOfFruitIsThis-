package org.firstinspires.ftc.teamcode.subsystems.transfer;

import com.arcrobotics.ftclib.command.CommandBase;

public class TransferNectarCommand extends CommandBase {
    TransferSubsystem transfer;
    public TransferNectarCommand(TransferSubsystem transfer){
        this.transfer = transfer;
        addRequirements(transfer);
    }

    @Override
    public void initialize(){
        transfer.nectar();
    }

    @Override
    public boolean isFinished(){
        return true;
    }
}
