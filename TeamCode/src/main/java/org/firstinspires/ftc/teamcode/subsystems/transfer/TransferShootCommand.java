package org.firstinspires.ftc.teamcode.subsystems.transfer;

import com.arcrobotics.ftclib.command.CommandBase;

public class TransferShootCommand extends CommandBase {
    TransferSubsystem transfer;
    public TransferShootCommand(TransferSubsystem transfer){
        this.transfer = transfer;
        addRequirements(transfer);
    }
    @Override
    public void initialize(){
        transfer.transfer();
    }
    @Override
    public boolean isFinished(){return true;}
}
