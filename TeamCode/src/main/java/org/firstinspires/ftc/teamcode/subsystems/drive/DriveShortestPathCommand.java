package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;

import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.FlowerRampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.LowerRampCommand;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.RaiseRampCommand;
import org.firstinspires.ftc.teamcode.subsystems.robot.StaticValues;

import java.lang.reflect.Array;
import java.util.ArrayList;
import java.util.List;

public class DriveShortestPathCommand extends CommandBase {
    Pose2d start;
    List<Pose2d> options;
    List<Pose2d> middles;
    Pose2d end;
    FlowerRampSubsystem ramp;

    DefaultGoToPointCommand toPoint;
    int i = 0;
    double shortestDist = -1;
    int shortestIndex = 0;

    public DriveShortestPathCommand(Pose2d start, List<Pose2d> options, List<Pose2d> middles, Pose2d end, DefaultGoToPointCommand toPoint, FlowerRampSubsystem ramp) {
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
            if (StaticValues.intakeAvailable(i)) {
                if (shortestDist == -1) {
                    shortestDist = dist;
                } else if (dist < shortestDist) {
                    shortestDist = dist;
                    shortestIndex = i;
                }
                i++;
            }
        }
    }

    @Override
    public boolean isFinished(){
        return true;
    }

    @Override
    public void end(boolean wasInterrupted){
        StaticValues.useIntake(shortestIndex);
        CommandScheduler.getInstance().schedule(
                new ConditionalCommand(
                        new SequentialCommandGroup(
                                new GoToPointWithDefaultCommand(middles.get(shortestIndex), toPoint),
                                new WaitCommand(500),
                                new LowerRampCommand(ramp),
                                new GoToPointWithDefaultCommand(options.get(shortestIndex), toPoint),
                                new WaitCommand(1000),
                                new GoToPointWithDefaultCommand(middles.get(shortestIndex), toPoint),
                                new WaitCommand(500),
                                new RaiseRampCommand(ramp)
                        ),
                        new SequentialCommandGroup(
                                new GoToPointWithDefaultCommand(options.get(shortestIndex), toPoint),
                                new WaitCommand(1000)
                        ),
                        () -> shortestIndex == 1 | shortestIndex == 2
                )
        );
        CommandScheduler.getInstance().run();
    }
}
