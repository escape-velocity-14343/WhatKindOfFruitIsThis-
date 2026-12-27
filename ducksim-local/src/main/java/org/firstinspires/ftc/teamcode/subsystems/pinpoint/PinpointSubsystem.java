package org.firstinspires.ftc.teamcode.subsystems.pinpoint;

import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.arcrobotics.ftclib.geometry.Translation2d;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.math.Pose;
import ducksim.Robot;

public final class PinpointSubsystem {
    public final Robot sim;
    public PinpointSubsystem(Robot sim) { this.sim = sim; }
    public PinpointSubsystem(HardwareMap hardware) { this(hardware.simulator()); }
    public Pose2d getPose() {
        Pose pose = sim.pose();
        return new Pose2d(pose.x() - 72, pose.y() - 72, new Rotation2d(pose.heading()));
    }
    public Pose2d getVelocityBetter() { return new Pose2d(); }
    public Rotation2d getHeading() { return getPose().getRotation(); }
    public Translation2d getTranslation() { return getPose().getTranslation(); }
    public Pose toField(Pose2d point) {
        double h = point.getRotation().getRadians();
        double length = sim.chassis().length() / 2, width = sim.chassis().width() / 2;
        double cos = Math.abs(Math.cos(h)), sin = Math.abs(Math.sin(h));
        double insetX = length * cos + width * sin + .03;
        double insetY = length * sin + width * cos + .03;
        return new Pose(Math.max(insetX, Math.min(144 - insetX, point.getX() + 72)),
                Math.max(insetY, Math.min(144 - insetY, point.getY() + 72)), h);
    }
    public void setPose(Pose2d point) { sim.setPose(toField(point)); }
}
