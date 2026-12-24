package org.firstinspires.ftc.teamcode.subsystems.drive;

import android.util.Log;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.geometry.Pose2d;

import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.FlowerRampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.robot.StaticValues;

import java.util.List;

public class CalcShortestPathCommand extends CommandBase {
    Pose2d start;
    List<Pose2d> options;
    List<Pose2d> middles;
    Pose2d end;
    FlowerRampSubsystem ramp;

    DefaultGoToPointCommand toPoint;
    int i = 0;
    double shortestDist = -1;
    int shortestIndex = 0;

    public CalcShortestPathCommand(Pose2d start, List<Pose2d> options, List<Pose2d> middles, Pose2d end, DefaultGoToPointCommand toPoint, FlowerRampSubsystem ramp) {
        this.start = start;
        this.options = options;
        this.middles = middles;
        this.end = end;
        this.toPoint = toPoint;
        this.ramp = ramp;
    }

    @Override
    public void initialize(){
        for (Pose2d option : options){
            double dist = start.getTranslation().getDistance(option.getTranslation()) + option.getTranslation().getDistance(end.getTranslation());
            if (!StaticValues.isintakeAvailable(i)) {
                Log.i("intake is available", ""+i);
                if (shortestDist == -1) {
                    shortestDist = dist;
                } else if (shortestDist < dist) {
                    shortestDist = dist;
                    shortestIndex = i;
                }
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
        Log.i("Auto3Tip", "" + shortestIndex);
        StaticValues.useIntake(shortestIndex);
    }
}
