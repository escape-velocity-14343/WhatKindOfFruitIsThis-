package ducksim;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** Java API shared by autonomous and driver-controlled programs. */
public final class Robot {
    final World world;
    public final Hub controlHub;
    public final Hub expansionHub;
    final PedroDrive pedro;
    Robot(World world, double latency) {
        this.world = world;
        controlHub = new Hub(world, false, latency);
        expansionHub = new Hub(world, true, latency);
        pedro = new PedroDrive(this);
    }
    public Phase phase() { return world.phase; }
    public boolean blue() { return world.side == 1; }
    public double time() { return world.elapsed; }
    public double phaseTime() { return world.elapsed - world.phaseStarted; }
    public double loopSeconds() { return world.loopSeconds; }
    public Controls controls() { return world.controls; }
    public Pose pose() { return controlHub.pose(); }
    public void setPose(Pose pose) { world.setPose(pose); }
    public Follower follower() { return pedro.follower; }
    public void follow(Path path) {
        pedro.follower.follow(path);
        world.route = java.util.stream.IntStream.rangeClosed(0, 120)
                .mapToObj(i -> path.get(i / 120.0)).toList();
    }
    public void drive(double forward, double left, double turn) {
        pedro.drive(new DrivePowers(forward, left, turn), true);
    }
    public void configureMecanum(MecanumProfile profile) {
        world.forwardSpeed = profile.forwardInchesPerSecond();
        world.strafeSpeed = profile.strafeInchesPerSecond();
        if (pedro.follower.algorithm() instanceof com.pedropathing.algorithm.Foresight foresight) {
            foresight.config.maxAchievableForwardVelocity.set(world.forwardSpeed);
            foresight.config.maxAchievableStrafeVelocity.set(world.strafeSpeed);
        }
    }
    public void configureChassis(ChassisProfile chassis) { world.setChassis(chassis); }
    public ChassisProfile chassis() { return world.chassis; }
    public void setFlowerRampLowered(boolean lowered) { world.lowerRamp = lowered; }
    public boolean flowerRampDown() { return world.rampProgress >= .99; }
    public void intake(boolean enabled) { expansionHub.setMotorPower(0, enabled ? 1 : 0); }
    public void setFloorNectarIntakeEnabled(boolean enabled) { world.floorNectarIntake = enabled; }
    public void setHumanPlayerNectarIntakeEnabled(boolean enabled) { world.humanPlayerNectarIntake = enabled; }
    /** Stages four loose pollen along the first tile seam for the simulator scenario. */
    public void stageTileLinePollen() { world.stageTileLinePollen(); }
    public int inventory() { return world.inventory.size(); }
    public void launch(double power) { world.launch(power); }
    public void setTurretYaw(double radians) {
        if (!Double.isFinite(radians)) throw new IllegalArgumentException("Turret yaw must be finite.");
        world.turretTarget = Math.IEEEremainder(radians, 2 * Math.PI);
    }
    public double turretYaw() { return world.turretYaw; }
    public void aimTurretAtHive() { world.aimTurretAtHive(); }
    public boolean launchAtHive() { return world.launchAtHive(); }
    public void placeInFlower() { world.place(); }
    public double flowerLiftInches() { return world.flowerLift; }
    public void drop() { world.drop(); }
    public void feedNectar() { world.feed(); }
    public void telemetry(String key, Object value) { world.telemetry(key, value); }
    public void log(String message) { System.err.println(message); }
}
