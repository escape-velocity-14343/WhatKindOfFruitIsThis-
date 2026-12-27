package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.math.Pose;
import ducksim.Controls;
import ducksim.Phase;
import ducksim.Program;
import ducksim.Robot;
import org.firstinspires.ftc.teamcode.shared.DriveLogic;
import static com.pedropathing.api.Paths.line;

public final class SimEntry implements Program {
    @Override public void start(Robot robot) {
        if (robot.phase() == Phase.AUTO) {
            Pose start = robot.pose();
            Pose target = start.withX(robot.blue() ? 112 : 32);
            robot.follow(line(start, target).constant(start));
        }
    }

    @Override public void loop(Robot robot) {
        if (robot.phase() != Phase.TELEOP) return;
        Controls pad = robot.controls();
        double[] powers = DriveLogic.mecanum(pad.forward(), pad.left(), pad.turn());
        for (int i = 0; i < powers.length; i++) robot.controlHub.setMotorPower(i, powers[i]);
        robot.intake(pad.intake());
        if (pad.launch()) robot.launch(1);
        if (pad.place()) robot.placeInFlower();
        if (pad.drop()) robot.drop();
        if (pad.feed()) robot.feedNectar();
        robot.telemetry("Source", "Shared TeamCode");
    }
}
