package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;

import java.lang.reflect.Array;
import java.util.ArrayList;
import java.util.List;

public class DriveShortestPathCommand extends CommandBase {
    Pose2d start;
    List<Pose2d> options;
    Pose2d end;

    DefaultGoToPointCommand toPoint;
    int i = 0;
    double shortestDist = -1;
    int shortestIndex = 0;

    public DriveShortestPathCommand(Pose2d start, List<Pose2d> options, Pose2d end, DefaultGoToPointCommand toPoint) {
        this.start = start;
        this.options = options;
        this.end = end;
        this.toPoint = toPoint;
    }

    @Override
    public void initialize(){
        for (Pose2d option : options){
            double dist = start.getTranslation().getDistance(option.getTranslation()) + option.getTranslation().getDistance(end.getTranslation());
            if (shortestDist == -1){
                shortestDist = dist;
            } else if (dist < shortestDist){
                shortestDist = dist;
                shortestIndex = i;
            }
            i++;
        }
    }

    @Override
    public boolean isFinished(){
        return true;
    }

    @Override
    public void end(boolean wasInterrupted){
        CommandScheduler.getInstance().schedule(
            new GoToPointWithDefaultCommand(options.get(shortestIndex), toPoint, 3.0, 10.0)
        );
        CommandScheduler.getInstance().run();
    }
}
