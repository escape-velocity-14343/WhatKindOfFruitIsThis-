package org.firstinspires.ftc.teamcode.subsystems.vision.apriltag;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.subsystems.LoggingConstants;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.turret.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.CameraBaseSubsystem;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;

import gay.zharel.fateweaver.telemetry.Fate;

@Config
public class ApriltagSubsystem extends CameraBaseSubsystem {
    Position cameraPosition = new Position(
            DistanceUnit.INCH,
            0,      // X (left/right)
            -4.0,   // Y (fore/back)
            12.0,   // Z (up/down)
            0       // acquisitionTime (0 is standard for static offsets)
    );

    YawPitchRollAngles cameraOrientation = new YawPitchRollAngles(
            AngleUnit.DEGREES,
            0,      // Yaw
            -135,   // Pitch (0 is pointing straight down)
            0,      // Roll
            0       // acquisitionTime
    );

    private final AprilTagProcessor aprilTagProcessor = new AprilTagProcessor.Builder()
            .setDrawAxes(true)
            .setDrawCubeProjection(true)
            .setDrawTagID(true)
            .setDrawTagOutline(true)
            .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
            .setNumThreads(2)
            .setCameraPose(cameraPosition, cameraOrientation)
            .build();

    public static CameraConfig config = new CameraConfig(
            "shooterCam",
            "Apriltag",
            false,
            640,
            480,
            VisionPortal.StreamFormat.MJPEG,
            new ProcessorConfig(
                    0, true
            )
    );

    // right goal up is true
    public boolean redHiveState = true;
    public boolean blueHiveState = true;

    public String team;
    public boolean myHiveState;
    PinpointSubsystem pinpointSubsystem;
    TurretSubsystem turret;

    public double turretOffset = 1.1527559; // distance between turret center and robot center (inches)

    private int counter = 0;

    public ArrayList<Pose2d> poses = new ArrayList<>();

    public ApriltagSubsystem(HardwareMap hardwareMap, int viewId, Telemetry telemetry, String team, PinpointSubsystem pinpointSubsystem, TurretSubsystem turret) {
        super(hardwareMap, viewId, telemetry, config);

        this.team = team;
        if (this.team.equals("RED")) {
            myHiveState = redHiveState;
        }
        else if (this.team.equals("BLUE")) {
            myHiveState = blueHiveState;
        }

        aprilTagProcessor.setDecimation(2.0f);

        buildVisionPortal(aprilTagProcessor);
        this.pinpointSubsystem = pinpointSubsystem;
        this.turret = turret;
    }

    @Override
    public void periodic() {
        super.periodic();
        ArrayList<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        Fate.log(getFateLogName() + "/Detections", detections == null ? 0 : detections.size());

        telemetry.addData("num detections", detections == null ? 0 : detections.size());
        //telemetry.addData("counter", counter);
        //counter++;

        String redAudience = "NA";
        String redScoring = "NA";
        String blueAudience = "NA";
        String blueScoring = "NA";

        double closestRange = 100.0;
        int closestRangeIndex = 0;

        int numDetections = detections.size();
        for (int i = 0; i < numDetections; i++) {
            AprilTagDetection detection = detections.get(i);

            //telemetry.addData("is it a cluster?", detection instanceof AprilTagClusterDetection);

            if (detection.ftcPose != null) {
                double range = detection.ftcPose.range;
                if (closestRange > range) {
                    closestRange = range;
                    closestRangeIndex = i;
                }
            }
            else {
                telemetry.addData("discrepancies", "ftcPose is null");
            }
        }

        telemetry.addData("discrepancies", "none");

        telemetry.addData("numDetections", numDetections);
        if (numDetections != 0) {
            AprilTagDetection detection = detections.get(closestRangeIndex);
            // Tip detection
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                String name = cluster.metadata.name.toUpperCase();
                double pitch = detection.ftcPose.pitch;
                double yaw = detection.ftcPose.yaw;

                telemetry.addData("hive name", name);
                telemetry.addData("pitch", pitch);
                telemetry.addData("yaw", detection.ftcPose.yaw);
                telemetry.addData("roll", detection.ftcPose.roll);

                if (name.equals("RED AUDIENCE")) {
                    redAudience = "" + pitch;
                    if (yaw < 35.0) {
                        redHiveState = true;
                    }
                    else {
                        redHiveState = false;
                    }
                } else if (name.equals("RED SCORING")) {
                    redScoring = "" + pitch;
                    if (yaw < 35.0) {
                        redHiveState = false;
                    }
                    else {
                        redHiveState = true;
                    }
                } else if (name.equals("BLUE AUDIENCE")) {
                    blueAudience = "" + pitch;
                    if (yaw < 35.0) {
                        blueHiveState = false;
                    }
                    else {
                        blueHiveState = true;
                    }
                } else if (name.equals("BLUE SCORING")) {
                    blueScoring = "" + pitch;
                    if (yaw < 35.0) {
                        blueHiveState = true;
                    }
                    else {
                        blueHiveState = false;
                    }
                }
            }
        }
        else {
            double pinpointX = pinpointSubsystem.getPose().getX();
            double pinpointY = pinpointSubsystem.getPose().getY();

            if (pinpointX < 0 && pinpointY < 0) { // in hive state true quadrant
                redHiveState = false;
                blueHiveState = false;
            }
            else if (pinpointX < 0 && pinpointY > 0) { // in hive state false quadrant
                redHiveState = true;
                blueHiveState = true;
            }

            telemetry.addData("hive name", "NOT DETECTED");
            telemetry.addData("pitch", "NOT DETECTED");
            telemetry.addData("yaw", "NOT DETECTED");
            telemetry.addData("roll", "NOT DETECTED");
        }

        if (team.equals("RED")) {
            myHiveState = redHiveState;
        }
        else if (team.equals("BLUE")) {
            myHiveState = blueHiveState;
        }

        //telemetry.addData("redAudience_", redAudience);
        //telemetry.addData("redScoring__", redScoring);
        //telemetry.addData("blueAudience", blueAudience);
        //telemetry.addData("blueScoring_", blueScoring);
    }

    public static Pose2d convertApriltagPoseToPose2d(AprilTagDetection detection) {
        return new Pose2d(detection.distanceUnit.toInches(detection.ftcPose.x),
                detection.distanceUnit.toInches(detection.ftcPose.y),
                new Rotation2d(detection.ftcPose.yaw));
    }

    public Pose2d getRobotPose(AprilTagDetection detection) {
        Pose3D robotPoseMinusTurret = detection.robotPose;
        double minusTurretRobotX = robotPoseMinusTurret.getPosition().x;
        double minusTurretRobotY = robotPoseMinusTurret.getPosition().y;
        double turretHeadingDegrees = robotPoseMinusTurret.getOrientation().getYaw(AngleUnit.DEGREES);
        double turretHeadingRadians = Math.toRadians(turretHeadingDegrees);

        double turretAngleDegrees = turret.getDegrees();
        double turretAngleRadians = Math.toRadians(turretAngleDegrees);

        double turretCenterX = minusTurretRobotX - ( turretOffset * Math.cos(turretHeadingRadians) );
        double turretCenterY = minusTurretRobotY - ( turretOffset * Math.sin(turretHeadingRadians) );

        double dx = minusTurretRobotX - turretCenterX;
        double dy = minusTurretRobotY - turretCenterY;
        double robotX = (dx * Math.cos(turretAngleRadians)) - (dy * Math.sin(turretAngleRadians)) + turretCenterX;
        double robotY = (dx * Math.sin(turretAngleRadians)) + (dy * Math.cos(turretAngleRadians)) + turretCenterY;

        double robotYaw = turretHeadingDegrees + turretAngleDegrees;

        return new Pose2d(robotX, robotY, Rotation2d.fromDegrees(robotYaw));
    }
}