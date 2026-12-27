import ducksim.*;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;

public class RobotCode implements Program {
    private boolean returning;
    private int shots;
    private double nextShot;

    @Override public void init(Robot robot) {
        robot.controlHub.setCacheMode(Hub.Cache.AUTO);
    }

    @Override public void start(Robot robot) {
        returning = false;
        shots = 0;
        nextShot = 0;
        if (robot.phase() == Phase.AUTO) {
            Pose start = robot.pose();
            Pose launch = spot(robot, 21, 21, 0);
            robot.follow(Paths.curve(start, spot(robot, 22, 64, 0), launch).linear(start, launch));
        }
    }

    @Override public void loop(Robot robot) {
        if (robot.phase() == Phase.TELEOP) {
            Controls pad = robot.controls();
            robot.drive(pad.forward(), pad.left(), pad.turn());
            robot.intake(pad.intake());
            robot.setFlowerRampLowered(pad.lowerRamp());
            if (pad.launch()) robot.launchAtHive();
            if (pad.place()) robot.placeInFlower();
            if (pad.drop()) robot.drop();
            if (pad.feed()) robot.feedNectar();
        } else if (!robot.follower().isBusy() && !returning) {
            if (shots < 4 && robot.phaseTime() >= nextShot) {
                if (robot.launchAtHive()) {
                    shots++;
                    nextShot = robot.phaseTime() + .38;
                }
            } else if (shots == 4 && robot.phaseTime() >= nextShot + .55) {
                Pose start = robot.pose();
                Pose park = spot(robot, 15, 108, .10);
                robot.follow(Paths.curve(start, spot(robot, 34, 72, 0), park).linear(start, park));
                returning = true;
            }
        }
        robot.telemetry("Program", robot.phase() == Phase.AUTO ? "Pedro cycle" : "Driver control");
        robot.telemetry("Pedro", robot.follower().isBusy() ? "Following" : "Ready");
        robot.telemetry("Inventory", robot.inventory());
    }

    private Pose spot(Robot robot, double x, double y, double heading) {
        return robot.blue() ? new Pose(144 - x, 144 - y, heading + Math.PI) : new Pose(x, y, heading);
    }
}
