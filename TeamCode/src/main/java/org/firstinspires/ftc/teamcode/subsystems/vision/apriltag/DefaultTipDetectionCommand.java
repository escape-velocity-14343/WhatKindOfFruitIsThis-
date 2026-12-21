package org.firstinspires.ftc.teamcode.subsystems.vision.apriltag;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionSubsystem;

import java.util.function.DoubleSupplier;

public class DefaultTipDetectionCommand extends CommandBase {
    VisionSubsystem vision;

    public DefaultTipDetectionCommand(VisionSubsystem vision){
        this.vision = vision;
        addRequirements(vision);
    }

    @Override
    public void execute(){
        if (vision.aprilTag.myHiveState){
            Robot.shootingPosition = new Pose2d(-15, -64, Rotation2d.fromDegrees(90));
        } else {
            Robot.shootingPosition = new Pose2d(-37, 56, Rotation2d.fromDegrees(-90));
        }
    }
}
