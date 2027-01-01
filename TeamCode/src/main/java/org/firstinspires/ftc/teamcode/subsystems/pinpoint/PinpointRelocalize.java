package org.firstinspires.ftc.teamcode.subsystems.pinpoint;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;

import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.transfer.TransferSubsystem;

public class PinpointRelocalize extends CommandBase {
    PinpointSubsystem pinpoint;
    public PinpointRelocalize(PinpointSubsystem pinpoint){
        this.pinpoint = pinpoint;
        addRequirements(pinpoint);
    }
    @Override
    public void initialize(){
        pinpoint.setPose(new Pose2d(-64.5, -63.45,Rotation2d.fromDegrees(0)));
    }
    @Override
    public boolean isFinished(){return true;}
}
