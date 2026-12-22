package org.firstinspires.ftc.teamcode.subsystems.commandGroups;

import static dev.nextftc.units.Units.RotationsPerMinute;

import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeMaxCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeOffCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeOnCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferNectarCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferOffCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferOnCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferSubsystem;

public class ShootCommandGroup extends SequentialCommandGroup {
    int duration = -1;
    public ShootCommandGroup(IntakeSubsystem intake, TransferSubsystem transfer, ShooterSubsystem shooter) {
        addCommands(
                new ConditionalCommand(
                        new IntakeMaxCommand(intake).alongWith(new TransferOnCommand(transfer)),
                        new IntakeOnCommand(intake).alongWith(new TransferOffCommand(transfer)),
                        () -> Math.abs(shooter.flywheel.getCurrentVelocity().into(RotationsPerMinute) - shooter.flywheel.getCurrentTargetVelocity().into(RotationsPerMinute)) < 280
                )
        );

        addRequirements(intake, transfer);
    }

    public ShootCommandGroup(IntakeSubsystem intake, TransferSubsystem transfer, ShooterSubsystem shooter, int duration) {
        this.duration = duration;
        addCommands(
                new WaitUntilCommand(() -> Math.abs(shooter.flywheel.getCurrentVelocity().into(RotationsPerMinute) - shooter.flywheel.getCurrentTargetVelocity().into(RotationsPerMinute)) < 280),
                new IntakeMaxCommand(intake).alongWith(new TransferOnCommand(transfer)).alongWith(new WaitCommand(duration)),
                new IntakeOnCommand(intake).alongWith(new TransferOffCommand(transfer))
        );
        addRequirements(intake, transfer);
    }
}