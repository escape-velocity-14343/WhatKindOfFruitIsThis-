package org.firstinspires.ftc.teamcode.subsystems.commandGroups;

import com.arcrobotics.ftclib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeOnCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeReverseCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferOffCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferReverseCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferSubsystem;

public class IntakeCommandGroup extends SequentialCommandGroup {
    public IntakeCommandGroup(IntakeSubsystem intake, TransferSubsystem transfer) {
        addCommands(
                new IntakeOnCommand(intake).alongWith(
                        new TransferOffCommand(transfer)
                )
        );

        addRequirements(intake, transfer);
    }
}