package org.firstinspires.ftc.teamcode.sim;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import ducksim.Controls;
import ducksim.Hub;
import ducksim.MecanumProfile;
import ducksim.ChassisProfile;
import ducksim.Phase;
import ducksim.Program;
import ducksim.Robot;
import org.firstinspires.ftc.teamcode.subsystems.drive.DefaultDriveCommand;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDriveSubsystem;
import java.util.Locale;
import java.util.Map;

public class TeamDriveTiming implements Program {
    private static final MecanumProfile DRIVE = new MecanumProfile(550, 104, 1, .75, .80);
    // Approximate footprint and lowered ramp envelope from the team's assembly, in millimeters.
    private static final ChassisProfile CHASSIS = ChassisProfile.millimeters(340, 360, 355, 256);
    private CommandScheduler scheduler;
    private TeamAuto auto;
    private double heading;
    private int samples;
    private double totalMs;
    private double peakMs;

    @Override public void init(Robot robot) {
        robot.configureMecanum(DRIVE);
        robot.configureChassis(CHASSIS);
        robot.setFloorNectarIntakeEnabled(false);
        robot.setHumanPlayerNectarIntakeEnabled(true);
        robot.telemetry("Drive", "550 rpm / 104 mm / 1:1");
    }

    @Override public void start(Robot robot) {
        samples = 0;
        totalMs = peakMs = 0;
        robot.controlHub.setCacheMode(Hub.Cache.MANUAL);
        robot.expansionHub.setCacheMode(Hub.Cache.MANUAL);
        var hardware = new HardwareMap(robot, Map.of(
                "driveFrontLeft", motor(robot.controlHub, 0, false),
                "driveFrontRight", motor(robot.controlHub, 1, true),
                "driveBackLeft", motor(robot.controlHub, 2, false),
                "driveBackRight", motor(robot.controlHub, 3, true)));
        if (robot.phase() == Phase.AUTO) {
            if (robot.blue()) throw new IllegalArgumentException("Auto_RED runs on the Red side. Select Red.");
            auto = new TeamAuto(robot, hardware, createAutonomous());
            robot.telemetry("Code", autoLabel());
            return;
        }
        scheduler = CommandScheduler.getInstance();
        var drivetrain = new MecanumDriveSubsystem(hardware, () -> heading);
        drivetrain.setDefaultCommand(new DefaultDriveCommand(
                () -> robot.controls().forward(), () -> robot.controls().left(),
                () -> -robot.controls().turn(), () -> heading, drivetrain));
    }

    protected org.firstinspires.ftc.teamcode.subsystems.robot.Robot createAutonomous() {
        return new org.firstinspires.ftc.teamcode.Auto_RED();
    }

    protected String autoLabel() { return "TeamCode / Auto_RED (2 Tip)"; }

    @Override public void loop(Robot robot) {
        if (auto != null) {
            auto.tick();
        } else if (scheduler != null) {
            robot.controlHub.clearBulkCache();
            robot.expansionHub.clearBulkCache();
            heading = Math.IEEEremainder(robot.pose().heading(), 2 * Math.PI);
            scheduler.run();
            robot.setFlowerRampLowered(robot.controls().lowerRamp());
            if (robot.controls().intake()) robot.intake(true);
            else robot.intake(false);
            if (robot.controls().launch()) robot.launchAtHive();
            if (robot.controls().place()) robot.placeInFlower();
            if (robot.controls().drop()) robot.drop();
            if (robot.controls().feed()) robot.feedNectar();
        } else return;
        double period = robot.loopSeconds() * 1000;
        totalMs += period;
        peakMs = Math.max(peakMs, period);
        samples++;
        if (samples == 1 || samples % 5 == 0) {
            if (auto == null) robot.telemetry("Code", "TeamCode / FTCLib drive");
            robot.telemetry("Sim interval avg / peak", String.format(Locale.ROOT, "%.2f / %.2f ms", totalMs / samples, peakMs));
            robot.telemetry("Samples", samples);
        }
    }

    @Override public void stop(Robot robot) {
        if (auto != null) {
            auto.stop();
            auto = null;
        }
        if (scheduler == null) return;
        scheduler.cancelAll();
        scheduler.reset();
        scheduler = null;
    }

    private static DcMotor motor(Hub hub, int port, boolean mirrored) {
        return new DcMotor() {
            private Direction direction = Direction.FORWARD;

            @Override public void setDirection(Direction value) { direction = value; }

            @Override public void setPower(double power) {
                boolean reverse = direction == Direction.REVERSE;
                hub.setMotorPower(port, reverse == mirrored ? power : -power);
            }
        };
    }
}
