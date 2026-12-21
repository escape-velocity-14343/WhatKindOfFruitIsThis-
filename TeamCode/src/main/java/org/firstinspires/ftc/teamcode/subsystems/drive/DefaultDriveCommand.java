package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;

import java.util.function.DoubleSupplier;

public class DefaultDriveCommand extends CommandBase {
    MecanumDriveSubsystem drive;
    PinpointSubsystem pinpoint;
    DoubleSupplier x, y, turn, heading;

    public DefaultDriveCommand(DoubleSupplier x, DoubleSupplier y, DoubleSupplier turn, DoubleSupplier botHeading, MecanumDriveSubsystem drive){
        this.x = x;
        this.y = y;
        this.turn = turn;
        this.heading = botHeading;
        this.drive = drive;
        addRequirements(drive);
    }

    @Override
    public void execute(){
        drive.driveFC(x.getAsDouble(), y.getAsDouble(), turn.getAsDouble(), heading.getAsDouble());
    }
}
