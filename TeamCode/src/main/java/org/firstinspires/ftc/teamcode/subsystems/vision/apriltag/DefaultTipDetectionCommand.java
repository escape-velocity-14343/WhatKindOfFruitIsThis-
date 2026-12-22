package org.firstinspires.ftc.teamcode.subsystems.vision.apriltag;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;

import org.firstinspires.ftc.teamcode.subsystems.robot.Robot;
import org.firstinspires.ftc.teamcode.subsystems.robot.StaticValues;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionSubsystem;

public class DefaultTipDetectionCommand extends CommandBase {
    VisionSubsystem vision;

    public DefaultTipDetectionCommand(VisionSubsystem vision){
        this.vision = vision;
        addRequirements(vision);
    }

    @Override
    public void execute(){
        if (vision.aprilTag.myHiveState){
            StaticValues.shootRight();
        } else {
            StaticValues.shootLeft();
        }
    }
}
