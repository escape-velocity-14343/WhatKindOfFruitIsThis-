package org.firstinspires.ftc.teamcode.subsystems.robot;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import ducksim.Hub;
import org.firstinspires.ftc.teamcode.sim.TeamAuto;
import org.firstinspires.ftc.teamcode.subsystems.drive.DefaultGoToPointCommand;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.flowerRamp.FlowerRampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionSubsystem;

public abstract class Robot {
    protected HardwareMap hardwareMap;
    protected ShooterSubsystem shooter;
    protected Intake intake;
    protected Transfer transfer;
    protected FlowerRampSubsystem ramp;
    protected VisionSubsystem vision;
    protected PinpointSubsystem pinpoint;
    protected MecanumDriveSubsystem drive;
    protected DefaultGoToPointCommand toPoint;
    protected final Telemetry telemetry = new Telemetry();
    private TeamAuto bridge;
    private boolean firstLoop;

    public abstract void runOpMode() throws InterruptedException;
    public final void bind(TeamAuto owner, HardwareMap hardware) {
        bridge = owner;
        hardwareMap = hardware;
    }
    protected void initialize() {
        var sim = bridge.robot();
        sim.controlHub.setCacheMode(Hub.Cache.MANUAL);
        sim.expansionHub.setCacheMode(Hub.Cache.MANUAL);
        pinpoint = new PinpointSubsystem(sim);
        drive = new MecanumDriveSubsystem(hardwareMap, () -> pinpoint.getPose().getRotation().getRadians());
        shooter = new ShooterSubsystem();
        intake = new Intake(sim);
        transfer = new Transfer();
        ramp = new FlowerRampSubsystem(sim);
        vision = new VisionSubsystem();
        ramp.raise();
    }
    protected void waitForStart() throws InterruptedException {
        bridge.awaitTick();
        firstLoop = true;
    }
    protected boolean opModeIsActive() throws InterruptedException {
        if (!firstLoop) bridge.awaitTick();
        firstLoop = false;
        return bridge.active();
    }
    protected void update() {
        var sim = bridge.robot();
        sim.controlHub.clearBulkCache();
        sim.expansionHub.clearBulkCache();
        sim.intake(true);
        CommandScheduler.getInstance().run();
    }
    public final class Telemetry {
        public void addData(String label, Object value) { bridge.robot().telemetry(label, value); }
        public void update() {}
    }
    public static final class Intake extends SubsystemBase {
        public final ducksim.Robot sim;
        Intake(ducksim.Robot sim) { this.sim = sim; }
    }
    public static final class Transfer extends SubsystemBase {}
}
