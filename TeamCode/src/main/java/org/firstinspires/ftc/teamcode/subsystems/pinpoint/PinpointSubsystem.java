package org.firstinspires.ftc.teamcode.subsystems.pinpoint;

import static dev.nextftc.units.Units.*;
import static org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH;
import static org.firstinspires.ftc.teamcode.subsystems.lib.Util.Pose2DConverter;

import android.util.Log;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.arcrobotics.ftclib.geometry.Translation2d;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import dev.nextftc.control.geometry.PoseVelocity2d;
import dev.nextftc.control.geometry.Vector2d;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.LoggingConstants;

import gay.zharel.fateweaver.telemetry.Fate;

import org.firstinspires.ftc.teamcode.util.TimeSource;
import org.firstinspires.ftc.teamcode.util.TimestampedData;


@Config
public class PinpointSubsystem extends SubsystemBase {
    GoBildaPinpointDriver pinpoint;
    Pose2D pose = new Pose2D(INCH, 0, 0, AngleUnit.DEGREES, 0);
    GoBildaPinpointDriver.DeviceStatus deviceStatus = GoBildaPinpointDriver.DeviceStatus.NOT_READY;

    public static boolean flipX = false;
    public static boolean flipY = false;
    // inches
    public static double xEncOffset = -4;
    public static double yEncOffset = -5.5;
    private double appliedXOffset = Double.NaN;
    private double appliedYOffset = Double.NaN;

    protected    Pose2D lastGoodPose = new Pose2D(INCH, 0, 0, AngleUnit.DEGREES, 0);
    public long currentTimestamp = 0;
    //FieldD fieldDrawing = new FieldDrawing();
    double turretOffsetX = -81 / 25.4;
    Pose2d offset = new Pose2d(0, 0, new Rotation2d(0));

    public PinpointSubsystem(HardwareMap hMap) {
        pinpoint = hMap.get(GoBildaPinpointDriver.class, "pinpoint");

        pinpoint.initialize();

        // pinpoint.setYawScalar(yawScalar);
//        pinpoint.recalibrateIMU();

        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        pinpoint.setEncoderDirections(
                flipX
                        ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                flipY
                        ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.setOffsets(xEncOffset, yEncOffset, INCH);
        appliedXOffset = xEncOffset;
        appliedYOffset = yEncOffset;
        // reset();
        deviceStatus = pinpoint.getDeviceStatus();
        //fieldDrawing = new FieldDrawing();
    }

    public PinpointSubsystem() {

    }

    @Override
    public void periodic() {
        // setOffsets sends two I2C writes. Only resend when Dashboard tuning changes them.
        if (xEncOffset != appliedXOffset || yEncOffset != appliedYOffset) {
            pinpoint.setOffsets(xEncOffset, yEncOffset, INCH);
            appliedXOffset = xEncOffset;
            appliedYOffset = yEncOffset;
        }
        pinpoint.update();
        if (Double.isNaN(pinpoint.getPosX(INCH))
                || Double.isNaN(pinpoint.getPosY(INCH))
                || (pinpoint.getPosX(INCH) == 0.0
                && pinpoint.getPosY(INCH) == 0.0
                && pinpoint.getHeading(AngleUnit.RADIANS) == 0.0
                && pinpoint.getVelX(INCH) == 0.0)) {
            pose = lastGoodPose;
            Log.i("%11", "pinpoint NaN value");
        } else {
            pose = pinpoint.getPosition();
            currentTimestamp = TimeSource.getTimestampNanos();
            lastGoodPose = pose;
        }

        if (pinpoint.getDeviceStatus() != deviceStatus) {
            Log.i("%Pinpoint Status Change", pinpoint.getDeviceStatus().toString());
            deviceStatus = pinpoint.getDeviceStatus();
        }
        //fieldDrawing.drawRobot(getPose());

        // log pose
        Fate.log("Pinpoint/robotPose", getPose(), LoggingConstants.poseSchema);
    }

    private Pose2D getSDKPose() {
        return pose;
    }

    public int[] getEncoderCounts() {
        return new int[] {pinpoint.getEncoderX(), pinpoint.getEncoderY()};
    }

    public Pose2d getPose() {
        return new Pose2d(
                getSDKPose().getX(INCH) + offset.getX(),
                getSDKPose().getY(INCH) + offset.getY(),
                Rotation2d.fromDegrees(getSDKPose().getHeading(AngleUnit.DEGREES)).plus(offset.getRotation()));
    }

    public TimestampedData<Pose2d> getTimestampedPose() {
        return new TimestampedData<>(getPose(), currentTimestamp);
    }

    public void setPose(Pose2d pose) {
        pinpoint.setPosition(Pose2DConverter(pose));
    }

    public void setTranslation(Translation2d translation) {
        pinpoint.setPosition(new Pose2D(INCH, translation.getX(), translation.getY(), AngleUnit.DEGREES, pinpoint.getHeading(AngleUnit.DEGREES)));
    }

    //@Override
    public void update() {
        pinpoint.update();
    }

    //@Override
    public Rotation2d getHeading() {
        return getPose().getRotation();
    }

    //@Override
    public Translation2d getTranslation() {
        return getPose().getTranslation();
    }

    /**
     * @return Velocity in inches per second.
     */

    public Pose2d getVelocity() {
        return new Pose2d(
                pinpoint.getVelX(INCH),
                pinpoint.getVelY(INCH),
                Rotation2d.fromDegrees(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES)));
    }

    public TimestampedData<PoseVelocity2d> getVelocityBetter() {
        return new TimestampedData<>(new PoseVelocity2d(
                new Vector2d<>(
                        InchesPerSecond.of(pinpoint.getVelX(INCH)),
                        InchesPerSecond.of(pinpoint.getVelY(INCH))
                ),
                DegreesPerSecond.of(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES))
        ), currentTimestamp);
    }

    //@Override
    public Rotation2d getAngularVelocity() {
        return getVelocity().getRotation();
    }

    //@Override
    public Translation2d getTranslationalVelocity() {
        return getVelocity().getTranslation();
    }

    public void reset() {
        pinpoint.resetPosAndIMU();
        lastGoodPose = new Pose2D(INCH, 0, 0, AngleUnit.DEGREES, 0);
    }
    public void resetIMU() {
        pinpoint.setHeading(0, AngleUnit.RADIANS);
    }
    public Rotation2d getRotationToPoint(Pose2d point){
        return new Rotation2d(AngleUnit.normalizeRadians(Math.PI+Math.atan2(point.getY() - getPose().getY(), point.getX() - getPose().getX())));
    }
    public Rotation2d getRotationToPointWithTurret(Pose2d point) {
        return new Rotation2d(AngleUnit.normalizeRadians(Math.PI+Math.atan2(point.getY() - turretOffsetX*getHeading().getSin() - getPose().getY(), point.getX() - turretOffsetX*getHeading().getCos() - getPose().getX())));
    }
    public void setOffset(Pose2d offset){
        this.offset = offset;
    }
    public void relocalize(Translation2d newPose){
        setOffset(new Pose2d(newPose.minus(getTranslation()), offset.getRotation()));
    }

}


