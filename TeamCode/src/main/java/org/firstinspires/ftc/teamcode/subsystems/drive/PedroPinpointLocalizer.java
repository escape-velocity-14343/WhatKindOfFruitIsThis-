package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.pedropathing.geometry.Pose;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Vector;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;

/** Reads the scheduler-owned Pinpoint snapshot; never initializes or polls a second driver. */
final class PedroPinpointLocalizer implements Localizer {
    private final PinpointSubsystem pinpoint;
    private double totalHeading;
    private double lastHeading;

    PedroPinpointLocalizer(PinpointSubsystem pinpoint) {
        this.pinpoint = pinpoint;
        lastHeading = pinpoint.getHeading().getRadians();
        totalHeading = lastHeading;
    }

    static Pose convert(Pose2d pose) {
        return new Pose(pose.getX(), pose.getY(), pose.getRotation().getRadians());
    }

    @Override public Pose getPose() { return convert(pinpoint.getPose()); }
    @Override public Pose getVelocity() { return convert(pinpoint.getVelocity()); }
    @Override public Vector getVelocityVector() { return new Vector(getVelocity()); }
    @Override public void setStartPose(Pose pose) { setPose(pose); }
    @Override public void setPose(Pose pose) {
        pinpoint.setPose(new Pose2d(pose.getX(), pose.getY(), new Rotation2d(pose.getHeading())));
        lastHeading = pose.getHeading();
        totalHeading = lastHeading;
    }
    @Override public void update() {
        double heading = pinpoint.getHeading().getRadians();
        totalHeading += Math.atan2(Math.sin(heading - lastHeading), Math.cos(heading - lastHeading));
        lastHeading = heading;
    }
    @Override public double getTotalHeading() { return totalHeading; }
    @Override public double getForwardMultiplier() { return 1; }
    @Override public double getLateralMultiplier() { return 1; }
    @Override public double getTurningMultiplier() { return 1; }
    // PoseTracker invokes this during construction. The existing subsystem owns IMU resets;
    // resetting here would overwrite the autonomous start heading.
    @Override public void resetIMU() {}
    @Override public double getIMUHeading() { return pinpoint.getHeading().getRadians(); }
    @Override public boolean isNAN() {
        Pose pose = getPose();
        return !Double.isFinite(pose.getX()) || !Double.isFinite(pose.getY())
                || !Double.isFinite(pose.getHeading());
    }
}
