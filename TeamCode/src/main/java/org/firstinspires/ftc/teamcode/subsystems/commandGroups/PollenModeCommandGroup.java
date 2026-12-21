package org.firstinspires.ftc.teamcode.subsystems.commandGroups;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.subsystems.shooter.rail.RailPollenCommand;
import org.firstinspires.ftc.teamcode.subsystems.shooter.rail.RailSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferPollenCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferSubsystem;

public class PollenModeCommandGroup extends SequentialCommandGroup {
    public PollenModeCommandGroup(RailSubsystem rail, TransferSubsystem transfer) {
        addCommands(
                new RailPollenCommand(rail).alongWith(
                        new TransferPollenCommand(transfer)
                )
        );

        addRequirements(rail, transfer);
    }
}
