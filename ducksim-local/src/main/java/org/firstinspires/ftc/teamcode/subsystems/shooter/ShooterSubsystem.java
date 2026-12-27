package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.teamcode.subsystems.robot.Robot.Telemetry;
public final class ShooterSubsystem extends SubsystemBase {
    public static boolean isAuton;
    public final Flywheel flywheel = new Flywheel();
    public final Turret turret;
    private final ducksim.Robot sim;
    public ShooterSubsystem() { sim = null; turret = new Turret(null); }
    public ShooterSubsystem(HardwareMap hardware, Telemetry telemetry) {
        sim = hardware.simulator();
        turret = new Turret(sim);
    }
    public void setPollenSupplier(BooleanSupplier pollen) {}
    public void update(Pose2d position, Pose2d velocity) {
        if (sim != null) sim.aimTurretAtHive();
    }
    public static final class Flywheel {
        public String getCurrentVelocity() { return "Simulated"; }
        public String getCurrentTargetVelocity() { return "Simulated"; }
    }
    public static final class Turret {
        private final ducksim.Robot sim;
        private Turret(ducksim.Robot sim) { this.sim = sim; }
        public void setDegrees(double degrees) {
            if (sim != null) sim.setTurretYaw(Math.toRadians(degrees));
        }
    }
}
