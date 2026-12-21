package org.firstinspires.ftc.teamcode.subsystems.commandGroups;

import com.arcrobotics.ftclib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeReverseCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.rail.RailPollenCommand;
import org.firstinspires.ftc.teamcode.subsystems.shooter.rail.RailSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferPollenCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferReverseCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.intake.IntakeCameraSubsystem;

public class RejectCommandGroup extends SequentialCommandGroup {
    public RejectCommandGroup(IntakeSubsystem intake, TransferSubsystem transfer) {
        addCommands(
                new IntakeReverseCommand(intake).alongWith(
                        new TransferReverseCommand(transfer)
                )
        );

        addRequirements(intake, transfer);
    }
}