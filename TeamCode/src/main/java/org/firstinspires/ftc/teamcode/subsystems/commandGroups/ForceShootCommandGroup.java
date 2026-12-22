package org.firstinspires.ftc.teamcode.subsystems.commandGroups;

import static dev.nextftc.units.Units.RotationsPerMinute;

import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeMaxCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeOnCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferOffCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferOnCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferSubsystem;

public class ForceShootCommandGroup extends SequentialCommandGroup {
    int duration = -1;

    public ForceShootCommandGroup(IntakeSubsystem intake, TransferSubsystem transfer) {
        addCommands(
                new IntakeMaxCommand(intake).alongWith(new TransferOnCommand(transfer))
        );

        addRequirements(intake, transfer);
    }
}