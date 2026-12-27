package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.arcrobotics.ftclib.geometry.Pose2d;
import com.pedropathing.api.Paths;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;

/** Runs a live waypoint from TeamCode through DuckSim's Pedro follower. */
public final class PedroGoToPointCommand extends DefaultGoToPointCommand {
    private Pose endpoint;
    private boolean pending = true;
    private double appliedPower = -1;

    public PedroGoToPointCommand(HardwareMap hardware, MecanumDriveSubsystem drive,
                                PinpointSubsystem pinpoint, Pose2d target) {
        super(drive, pinpoint, target);
    }
    @Override public void initialize() { pending = true; }
    @Override public void setTarget(Pose2d point) { super.setTarget(point); pending = true; }
    @Override public void execute() {
        double power = Math.max(.01, Math.min(1, maxTranslationPower));
        if (power != appliedPower && pinpoint.sim.follower().algorithm() instanceof Foresight algorithm) {
            algorithm.config.maxPathSpeed.set(power);
            appliedPower = power;
        }
        if (!pending) return;
        Pose start = pinpoint.sim.pose();
        endpoint = pinpoint.toField(target);
        pending = false;
        if (start.distance(endpoint) < .1) pinpoint.sim.follower().hold(endpoint);
        else pinpoint.sim.follow(Paths.line(start, endpoint).linear(start, endpoint));
        pinpoint.sim.telemetry("Waypoint", String.format(java.util.Locale.ROOT, "%.1f, %.1f", target.getX(), target.getY()));
    }
    @Override public boolean isDone() {
        if (pending || endpoint == null) return false;
        var current = pinpoint.sim.pose();
        double error = Math.IEEEremainder(endpoint.heading() - current.heading(), 2 * Math.PI);
        return endpoint.distance(current) < tol && Math.abs(error) < Math.toRadians(hTol);
    }
    @Override public void end(boolean interrupted) {
        pinpoint.sim.follower().stop();
        pending = true;
    }
}
