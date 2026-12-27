package ducksim;

import com.pedropathing.algorithm.*;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.*;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.*;
import com.pedropathing.math.*;
import java.util.Map;

final class PedroDrive implements Drivetrain {
    final Robot robot;
    final Follower follower;
    boolean brake = true;
    PedroDrive(Robot robot) {
        this.robot = robot;
        var localizer = new Localizer() {
            private MotionState state = MotionState.zero();
            public void setPose(Pose pose) { robot.setPose(pose); update(); }
            public MotionState state() { return state; }
            public void update() {
                state = MotionState.ofVelocity(robot.pose(), robot.world.velocity);
            }
            public void reset() { update(); }
        };
        var config = new ForesightConfig(c -> {
            c.headingFeedback.set(Controller.pid(1.25, 0, 0));
            c.forwardTranslational.set(Controller.pid(0.085, 0, 0));
            c.strafeTranslational.set(Controller.pid(0.095, 0, 0));
            c.brake.set(Controller.pvs(0.018, 0, 0));
            c.coast.set(Controller.pvs(0.018, 0, 0));
            c.maxAchievableForwardVelocity.set(World.FORWARD_SPEED);
            c.maxAchievableStrafeVelocity.set(World.STRAFE_SPEED);
            c.naturalForwardDeceleration.set(82.0);
            c.naturalStrafeDeceleration.set(76.0);
            c.linearBrakeCoefficients.set(Matrix.diag(0.045, 0.045));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.004, 0.0045));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04, 0.015));
            c.maxPathSpeed.set(0.8);
            c.translationalConstraint.set(1.0);
            c.velocityConstraint.set(2.0);
            c.timeoutConstraint.set(900.0);
        });
        follower = new Follower(localizer, this, new Foresight(config));
    }
    private static double[] wheels(DrivePowers p) {
        double f = p.forward(), s = p.strafe(), t = p.turn();
        return new double[]{f - s - t, f + s + t, f + s - t, f - s + t};
    }
    public void drive(DrivePowers powers, boolean manual) {
        double[] values = wheels(powers);
        double scale = 1;
        for (double value : values) scale = Math.max(scale, Math.abs(value));
        for (int i = 0; i < 4; i++) values[i] = World.clamp(values[i] / scale, -1, 1);
        robot.controlHub.drive(values);
    }
    public double maxScaling(DrivePowers current, DrivePowers delta) {
        double result = 1;
        double[] a = wheels(current), b = wheels(delta);
        for (int i = 0; i < 4; i++) {
            if (Math.abs(b[i]) > 1e-9) result = Math.min(result, (Math.copySign(1, b[i]) - a[i]) / b[i]);
        }
        return Math.max(0, result);
    }
    public double interpolateVelocity(double x, double y, double theta) {
        return 1 / (Math.abs(Math.cos(theta)) / x + Math.abs(Math.sin(theta)) / y);
    }
    public void stop() { stop(true); }
    public void stop(boolean brake) {
        this.brake = brake;
        drive(DrivePowers.zero(), false);
    }
    public Map<String, Object> debug() { return Map.of("brake", brake); }
}
