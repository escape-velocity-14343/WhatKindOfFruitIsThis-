package org.firstinspires.ftc.teamcode.subsystems.drive;

import android.util.Log;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.geometry.Pose2d;

import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.FlowerRampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.robot.StaticValues;

import java.util.List;
import java.util.function.Supplier;

public class CalcShortestPathCommand extends CommandBase {
    Pose2d start;
    List<Pose2d> options;
    List<Pose2d> middles;
    Pose2d end;

    int i = 0;
    double shortestDist = -1;
    int shortestIndex = 0;

    public CalcShortestPathCommand(Supplier<Pose2d> start, List<Pose2d> options, List<Pose2d> middles, Supplier<Pose2d> end) {
        this.start = start.get();
        this.options = options;
        this.middles = middles;
        this.end = end.get();
    }

    @Override
    public void initialize(){
        Log.i("Auto3Tip", "shooting pos is: " + end.getX() + "," + end.getX());
        for (Pose2d option : options){
            double dist = start.getTranslation().getDistance(option.getTranslation()) + option.getTranslation().getDistance(end.getTranslation());
            if (!StaticValues.isUsed(i)) {
                Log.i("Auto3Tip", "intake is available: "+i);
                if (shortestDist == -1) {
                    shortestDist = dist;
                    shortestIndex = i;
                } else if (shortestDist > dist) {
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
        Log.i("Auto3Tip", "shortest path index: " + shortestIndex);
        StaticValues.useIntake(shortestIndex);
    }
}
