package org.firstinspires.ftc.teamcode.subsystems.vision.apriltag;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.LoggingConstants;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.CameraBaseSubsystem;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;

import gay.zharel.fateweaver.telemetry.Fate;

@Config
public class ApriltagSubsystem extends CameraBaseSubsystem {
    private final AprilTagProcessor aprilTagProcessor = new AprilTagProcessor.Builder()
            .setDrawAxes(true)
            .setDrawCubeProjection(true)
            .setDrawTagID(true)
            .setDrawTagOutline(true)
            .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
            .setNumThreads(2)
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

    private int counter = 0;

    public ArrayList<Pose2d> poses = new ArrayList<>();

    public ApriltagSubsystem(HardwareMap hardwareMap, int viewId, Telemetry telemetry, String team, PinpointSubsystem pinpointSubsystem) {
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

            double range = detection.ftcPose.range;
            if (closestRange > range) {
                closestRange = range;
                closestRangeIndex = i;
            }
        }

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
                    } else redHiveState = false;
                } else if (name.equals("RED SCORING")) {
                    redScoring = "" + pitch;
                    if (yaw < 35.0) {
                        redHiveState = false;
                    } else redHiveState = true;
                } else if (pinpointSubsystem.getPose().getY() < 0){
                    redHiveState = false;
                } else if (pinpointSubsystem.getPose().getY() > 0){
                    redHiveState = true;
                } else if (name.equals("BLUE AUDIENCE")) {
                    blueAudience = "" + pitch;
                    if (yaw < 35.0) {
                        blueHiveState = false;
                    } else blueHiveState = true;
                } else if (name.equals("BLUE SCORING")) {
                    blueScoring = "" + pitch;
                    if (yaw < 35.0) {
                        blueHiveState = true;
                    } else {
                        blueHiveState = false;
                    }
                } else if (pinpointSubsystem.getPose().getY() < 0){
                     blueHiveState = false;
                } else if (pinpointSubsystem.getPose().getY() > 0){
                    blueHiveState = true;
                }
            }
        }
        else {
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
}