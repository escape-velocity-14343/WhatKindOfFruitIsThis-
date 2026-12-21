package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.Robot;

public class ShooterReadyToggleCommand extends SequentialCommandGroup {
    public ShooterReadyToggleCommand(){
        addCommands(
                new ConditionalCommand(
                        new InstantCommand(() -> Robot.isShooterReady = false),
                        new InstantCommand(() -> Robot.isShooterReady = true),
                        () -> Robot.isShooterReady
                )
        );
    }
}
