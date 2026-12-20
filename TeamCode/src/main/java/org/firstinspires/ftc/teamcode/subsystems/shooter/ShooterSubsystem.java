package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.arcrobotics.ftclib.geometry.Transform2d;
import com.arcrobotics.ftclib.geometry.Translation2d;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import dev.nextftc.control.geometry.PoseVelocity2d;
import dev.nextftc.units.measuretypes.Angle;
import dev.nextftc.units.measuretypes.AngularVelocity;
import gay.zharel.fateweaver.schemas.CustomStructSchema;
import gay.zharel.fateweaver.schemas.DoubleSchema;
import gay.zharel.fateweaver.schemas.EnumSchema;
import gay.zharel.fateweaver.telemetry.Fate;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.LoggingConstants;
import org.firstinspires.ftc.teamcode.subsystems.PositionConstants;
import org.firstinspires.ftc.teamcode.subsystems.lib.TunableInterpLUT;
import org.firstinspires.ftc.teamcode.subsystems.shooter.flywheel.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.turret.TurretSubsystem;
import org.firstinspires.ftc.teamcode.util.DataInterpolator;
import org.firstinspires.ftc.teamcode.util.TimeSource;
import org.firstinspires.ftc.teamcode.util.TimestampedData;

import java.util.Arrays;
import java.util.function.BooleanSupplier;
import java.util.stream.Collectors;

import static dev.nextftc.units.Units.*;
import static java.lang.Math.min;
import static org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants.*;

@Config
// ok hello basically this one does all the aiming calculations and the other
// smaller ones do all the everything else ok thank you bye
public class ShooterSubsystem extends SubsystemBase {
    public TunableInterpLUT pollenVelocity = new TunableInterpLUT();
    public TunableInterpLUT pollenTOF = new TunableInterpLUT();
    public TunableInterpLUT nectarVelocity = new TunableInterpLUT();
    public TunableInterpLUT nectarTOF = new TunableInterpLUT();
    public BooleanSupplier isPollen = () -> true;
    public static Boolean isAuton = false;
    public static double rpmOffset = 0;

    public TunableInterpLUT getFlywheelUsing() {
        return isPollen.getAsBoolean() ? pollenVelocity : nectarVelocity;
    }



    /**
     * which thing are we shooting
     */
    public enum ShooterElement {
        NECTAR,
        POLLEN
    }

    public static class ShooterState {
        public AngularVelocity flywheelAngVel;
        public Angle turretAngle;
        public ShooterElement element;

        public ShooterState(AngularVelocity flywheelAngVel, Angle turretAngle, ShooterElement element) {
            this.flywheelAngVel = flywheelAngVel;
            this.turretAngle = turretAngle;
            this.element = element;
        }
    }

    // converts the shooter state to a loggable thing
    public final CustomStructSchema<ShooterState> shooterStateSchema = new CustomStructSchema<>(
            "ShooterState",
            Arrays.asList("flywheelRpm", "turretDegrees", "shooterElement"),
            Arrays.asList(DoubleSchema.INSTANCE,
                    DoubleSchema.INSTANCE, new EnumSchema<ShooterElement>(ShooterElement.class)),
            (s) ->
                    Arrays.asList(
                            s.flywheelAngVel.into(RotationsPerMinute),
                            s.turretAngle.into(Degrees),
                            s.element)
    );
    public FlywheelSubsystem flywheel;
    //public RailSubsystem rail;
    public TurretSubsystem turret;
    public ShooterState state = new ShooterState(
            RotationsPerMinute.of(0.0),
            Degrees.of(0.0),
            ShooterElement.POLLEN
    );

    public DataInterpolator<PoseVelocity2d> velocityInterpolator = new DataInterpolator<PoseVelocity2d>(
            PoseVelocity2d::plus,
            PoseVelocity2d::times,
            PoseVelocity2d.zero
    );
    private final Telemetry telemetry;

    public ShooterSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        updateLuts();
        this.flywheel = new FlywheelSubsystem(hardwareMap, isPollen);
        //this.rail = new RailSubsystem(hardwareMap);
        this.turret = new TurretSubsystem(hardwareMap, telemetry);
        this.telemetry = telemetry;

        velocityInterpolator.setKeepSeconds(0.5);
    }

    public void setPollenSupplier(BooleanSupplier isPollen) {
        this.isPollen = isPollen;
        this.flywheel.isPollen = isPollen;
    }

    /**
     * implement when we start actually aiming! sets all the targets that we want
     */
    public void update(Pose2d robotPose, TimestampedData<PoseVelocity2d> robotVelocity) {
        if (isAuton){
            autoOffset = -200;
        } else{
            autoOffset = 0;
        }
        // update luts
        updateLuts();

        this.velocityInterpolator.addData(robotVelocity);

        this.state = calculateTargetShooterState(robotPose);
        this.turret.setDegrees(state.turretAngle.into(Degrees));
        this.flywheel.setTargetVelocity(state.flywheelAngVel);
        Fate.log("Shooter/TargetState", state, shooterStateSchema);
        Fate.log("Shooter/CurrentState", new ShooterState(
                flywheel.getCurrentVelocity(),
                state.turretAngle,
                state.element
        ), shooterStateSchema);
    }

    public ShooterState calculateTargetShooterState(Pose2d robotPose) {

        PoseVelocity2d robotVelocity = velocityInterpolator.getData(TimeSource.getTimestamp() - offsetSeconds);

        Fate.log("Shooter/RobotVel", new Pose2d(
                robotVelocity.linearVel.x.into(InchesPerSecond),
                robotVelocity.linearVel.y.into(InchesPerSecond),
                Rotation2d.fromDegrees(robotVelocity.angVel.into(DegreesPerSecond))
        ), LoggingConstants.poseSchema);

        // this will auto-rotate the turret offset to be correct
        Pose2d turretPose = robotPose.plus(new Transform2d(PositionConstants.TURRET_OFFSET, new Rotation2d()));

        double shadowOffset = getGoalXOffset(turretPose);
        shadowOffset = 0.0; // TURNING OFF SHADOW OFFSET FOR NOW ATTENTION YO REMOVE THIS LINE IF YOU WANT SOME SHADOW OFFSETS YO

        PositionConstants.goalXOffset = shadowOffset;
        PositionConstants.goalYOffset = 0.0;

        Pose2d goalPose = PositionConstants.getGoalPose();

        Fate.log("Goal/StaticGoalPose", goalPose, LoggingConstants.poseSchema);

        double distance = robotPose.getTranslation().getDistance(goalPose.getTranslation());

        if (enableSOTM) {
            double tof = isPollen.getAsBoolean() ? pollenTOF.get(distance) : nectarTOF.get(distance);

            PositionConstants.goalXOffset = (robotVelocity.linearVel.x.into(InchesPerSecond) * tof) + shadowOffset;
            PositionConstants.goalYOffset = (robotVelocity.linearVel.y.into(InchesPerSecond) * tof);

            for (int i = 0; i < 10; i++) {
                Fate.log("Shooter/SOTM/Iteration" + i, tof);
                Fate.log("Shooter/SOTM/Iteration" + i + "d", distance);

                goalPose = PositionConstants.getGoalPose();

                distance = robotPose.getTranslation().getDistance(goalPose.getTranslation());
                tof = isPollen.getAsBoolean() ? pollenTOF.get(distance) : nectarTOF.get(distance);

                PositionConstants.goalXOffset = (robotVelocity.linearVel.x.into(InchesPerSecond) * tof) + shadowOffset;
                PositionConstants.goalYOffset = (robotVelocity.linearVel.y.into(InchesPerSecond) * tof);
            }
        }
        Fate.log("Goal/GoalPose", goalPose, LoggingConstants.poseSchema);

        Translation2d differenceBetweenPoses = goalPose.getTranslation().minus(turretPose.getTranslation());
        // find angle: atan2 + subtract robot heading
        Angle turretAngle = Radians.of(
                        AngleUnit.normalizeRadians(
                                Math.atan2(differenceBetweenPoses.getY(), differenceBetweenPoses.getX())
                                        - robotPose.getRotation().getRadians()))
                .times(-1);

        boolean pollen = isPollen.getAsBoolean();

        AngularVelocity flywheelVelocity = RotationsPerMinute.of(rpmOffset + getFlywheelUsing().get(Range.clip(robotPose.getTranslation().getDistance(PositionConstants.getGoalPose().getTranslation())
                , min(pollenDistances[0], nectarDistances[0]) + 0.1,
                Math.max(pollenDistances[pollenDistances.length - 1], nectarDistances[nectarDistances.length - 1]) - 0.1)));

        return new ShooterState(
                flywheelVelocity,
                turretAngle,
                pollen ? ShooterElement.POLLEN : ShooterElement.NECTAR
        );
    }

    public double getGoalXOffset(Pose2d turretPose) {
        Pose2d highXWall = PositionConstants.getGoalPose().plus(new Transform2d(
                new Translation2d(10.0, 0.0), new Rotation2d()
        ));

        Pose2d lowXWall = PositionConstants.getGoalPose().plus(new Transform2d(
                new Translation2d(-10.0, 0.0), new Rotation2d()
        ));

        Translation2d deltaHigh = turretPose.getTranslation().minus(highXWall.getTranslation());
        Translation2d deltaLow = turretPose.getTranslation().minus(lowXWall.getTranslation());

        double highD = deltaHigh.getNorm();
        double lowD = deltaLow.getNorm();

        double highAlpha = Math.atan2(radiusOfPollenInches, highD);
        double lowAlpha = Math.atan2(radiusOfPollenInches, lowD);

        double highTheta = Math.atan2(deltaHigh.getY(), deltaHigh.getX());
        double lowTheta = Math.atan2(deltaLow.getY(), deltaLow.getX());

        highTheta += Math.copySign(highAlpha, highTheta);
        lowTheta += Math.copySign(lowAlpha, lowTheta);

        return radiusOfPollenInches * (smartTurretAimHighMult / Math.cos(highTheta) - smartTurretAimLowMult / Math.cos(lowTheta));
    }

    public void updateLuts() {
        pollenVelocity.mX = Arrays.stream(pollenDistances).boxed().collect(Collectors.toList());
        pollenVelocity.mY = Arrays.stream(pollenFlywheelRpms).boxed().collect(Collectors.toList());
        pollenVelocity.createLUT();

        pollenTOF.mX = Arrays.stream(pollenDistances).boxed().collect(Collectors.toList());
        pollenTOF.mY = Arrays.stream(pollenTOFSeconds).boxed().collect(Collectors.toList());
        pollenTOF.createLUT();

        nectarVelocity.mX = Arrays.stream(nectarDistances).boxed().collect(Collectors.toList());
        nectarVelocity.mY = Arrays.stream(nectarFlywheelRpms).boxed().collect(Collectors.toList());
        nectarVelocity.createLUT();

        nectarTOF.mX = Arrays.stream(nectarDistances).boxed().collect(Collectors.toList());
        nectarTOF.mY = Arrays.stream(nectarTOFSeconds).boxed().collect(Collectors.toList());
        nectarTOF.createLUT();
    }

}
