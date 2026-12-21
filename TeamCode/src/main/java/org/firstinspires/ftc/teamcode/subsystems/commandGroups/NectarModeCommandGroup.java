package org.firstinspires.ftc.teamcode.subsystems.commandGroups;

import com.arcrobotics.ftclib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.subsystems.shooter.rail.RailNectarCommand;
import org.firstinspires.ftc.teamcode.subsystems.shooter.rail.RailPollenCommand;
import org.firstinspires.ftc.teamcode.subsystems.shooter.rail.RailSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferNectarCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferPollenCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferSubsystem;

public class NectarModeCommandGroup extends SequentialCommandGroup {
    public NectarModeCommandGroup(RailSubsystem rail, TransferSubsystem transfer) {
        addCommands(
                new RailNectarCommand(rail).alongWith(
                        new TransferNectarCommand(transfer)
                )
        );

        addRequirements(rail, transfer);
    }
}