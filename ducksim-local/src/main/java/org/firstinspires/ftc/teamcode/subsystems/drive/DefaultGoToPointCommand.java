package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;

/** Desktop command contract for the team's waypoint wrappers. */
public abstract class DefaultGoToPointCommand extends CommandBase {
    protected final PinpointSubsystem pinpoint;
    protected Pose2d target;
    protected double tol = 6.7, hTol = 6.7;
    public double maxTranslationPower = 1.0;

    protected DefaultGoToPointCommand(MecanumDriveSubsystem drive, PinpointSubsystem pinpoint, Pose2d target) {
        this.pinpoint = pinpoint;
        this.target = target;
        addRequirements(drive);
    }
    public void setTolerances(double linear, double heading) { tol = linear; hTol = heading; }
    public void setTarget(Pose2d next) { target = next; }
    public abstract boolean isDone();
}
