package org.firstinspires.ftc.teamcode.subsystems.commandGroups;

import com.arcrobotics.ftclib.command.CommandBase;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.robot.Robot;

public final class ShootCommandGroup extends CommandBase {
    private final Robot.Intake intake;
    private final double duration;
    private double start;
    public ShootCommandGroup(Robot.Intake intake, Robot.Transfer transfer, ShooterSubsystem shooter, int millis) {
        this.intake = intake;
        duration = millis / 1000.0;
        addRequirements(intake, transfer);
    }
    @Override public void initialize() { start = intake.sim.time(); intake.sim.telemetry("Shooter", "Firing"); }
    @Override public void execute() { intake.sim.launchAtHive(); }
    @Override public boolean isFinished() { return intake.sim.time() - start >= duration; }
    @Override public void end(boolean interrupted) { intake.sim.telemetry("Shooter", "Idle"); }
}
