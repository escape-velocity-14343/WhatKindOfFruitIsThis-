package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.AutoRed3Tip;
import org.firstinspires.ftc.teamcode.subsystems.robot.Robot;

public final class TeamThreeTipTiming extends TeamDriveTiming {
    @Override public void init(ducksim.Robot robot) {
        super.init(robot);
        if (!robot.blue()) {
            robot.stageTileLinePollen();
            if (robot.phase() == ducksim.Phase.AUTO) {
                robot.setPose(new com.pedropathing.math.Pose(54.8, robot.chassis().length() / 2, Math.PI / 2));
            }
        }
    }

    @Override protected Robot createAutonomous() { return new AutoRed3Tip(); }

    @Override protected String autoLabel() { return "TeamCode / AutoRed3Tip"; }
}
