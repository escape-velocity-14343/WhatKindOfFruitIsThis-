package org.firstinspires.ftc.teamcode.subsystems.transfer;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;

public class TransferOffCommand extends CommandBase {
    TransferSubsystem transferSubsystem;
    public TransferOffCommand(TransferSubsystem transfer){
        this.transferSubsystem = transfer;
        addRequirements(transfer);
    }
    @Override
    public void initialize(){
        transferSubsystem.off();
    }
    @Override
    public boolean isFinished(){return true;}
}
