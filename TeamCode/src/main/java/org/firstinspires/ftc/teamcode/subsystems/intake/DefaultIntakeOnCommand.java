package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferSubsystem;

public class DefaultIntakeOnCommand extends CommandBase {
    IntakeSubsystem intakeSubsystem;
    TransferSubsystem transferSubsystem;
    public DefaultIntakeOnCommand(IntakeSubsystem intake, TransferSubsystem transfer){
        this.intakeSubsystem = intake;
        this.transferSubsystem = transfer;
        addRequirements(intake);
    }
    @Override
    public void execute(){
        intakeSubsystem.on();
        transferSubsystem.off();
    }
}
