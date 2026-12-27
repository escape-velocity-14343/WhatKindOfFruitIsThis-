package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.arcrobotics.ftclib.geometry.Pose2d;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.ftc.drivetrains.Mecanum;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;

/** Pedro adapter for the existing autonomous waypoint command API. */
public final class PedroGoToPointCommand extends DefaultGoToPointCommand {
    private final Follower follower;
    private boolean pendingPath = true;
    private boolean started;

    public PedroGoToPointCommand(HardwareMap hardwareMap, MecanumDriveSubsystem drive,
                                 PinpointSubsystem pinpoint, Pose2d target) {
        super(drive, pinpoint, target);
        follower = new Follower(PedroConstants.follower(), new PedroPinpointLocalizer(pinpoint),
                new Mecanum(hardwareMap, PedroConstants.drivetrain()));
    }

    @Override public void initialize() {
        pendingPath = true;
        started = false;
    }

    @Override public void execute() {
        currentPose = pinpoint.getPose();
        follower.setMaxPower(Math.max(0, Math.min(1, maxTranslationPower)));
        if (pendingPath) {
            Pose start = PedroPinpointLocalizer.convert(currentPose);
            Pose end = PedroPinpointLocalizer.convert(target);
            // Zero-length curves are undefined. Holding also handles heading-only moves.
            if (Math.hypot(end.getX() - start.getX(), end.getY() - start.getY()) < 1e-6) {
                follower.holdPoint(end);
            } else {
                Path path = new Path(new BezierLine(start, end), PathConstraints.defaultConstraints.copy());
                path.setLinearHeadingInterpolation(start.getHeading(), end.getHeading());
                path.setTranslationalConstraint(tol);
                path.setHeadingConstraint(Math.toRadians(hTol));
                follower.followPath(path, true);
            }
            pendingPath = false;
            started = true;
        }
        follower.update();
    }

    @Override public void setTarget(Pose2d target) {
        this.target = target;
        pendingPath = true;
        started = false;
    }

    @Override public boolean isDone() {
        if (!started || pendingPath || currentPose == null) return false;
        double error = target.getRotation().getRadians() - currentPose.getRotation().getRadians();
        // Do not report success merely because Pedro's endpoint timeout or stuck timer elapsed.
        return currentPose.getTranslation().getDistance(target.getTranslation()) < tol
                && Math.abs(Math.atan2(Math.sin(error), Math.cos(error))) < Math.toRadians(hTol);
    }

    @Override public void end(boolean interrupted) {
        follower.breakFollowing();
        drive.drive(0, 0, 0);
        started = false;
        pendingPath = true;
    }
}
