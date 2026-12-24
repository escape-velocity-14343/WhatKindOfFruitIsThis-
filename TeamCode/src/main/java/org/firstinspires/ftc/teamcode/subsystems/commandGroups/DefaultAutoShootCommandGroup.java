package org.firstinspires.ftc.teamcode.subsystems.commandGroups;

import static dev.nextftc.units.Units.RotationsPerMinute;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeMaxCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeOffCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeOnCommand;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferOffCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferOnCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferReverseCommand;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferSubsystem;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public class DefaultAutoShootCommandGroup extends CommandBase {
    IntakeSubsystem intake;
    TransferSubsystem transfer;
    ShooterSubsystem shooter;
    BooleanSupplier isShooterReady;
    DoubleSupplier x;
    DoubleSupplier y;

    public DefaultAutoShootCommandGroup(IntakeSubsystem intake, TransferSubsystem transfer, ShooterSubsystem shooter, BooleanSupplier isShooterReady, DoubleSupplier robotX, DoubleSupplier robotY){
        this.intake = intake;
        this.transfer = transfer;
        this.shooter = shooter;
        this.isShooterReady = isShooterReady;
        this.x = robotX;
        this.y = robotY;
    }

    @Override
    public void execute() {
        if (Math.abs(y.getAsDouble()) > Math.abs(x.getAsDouble()) * 1.8 + 2 && Math.abs(shooter.flywheel.getCurrentVelocity().into(RotationsPerMinute) - shooter.flywheel.getCurrentTargetVelocity().into(RotationsPerMinute)) < 280 && isShooterReady.getAsBoolean()){
            CommandScheduler.getInstance().schedule(
                    new IntakeMaxCommand(intake).alongWith(new TransferOnCommand(transfer))
            );
        }
    }
}