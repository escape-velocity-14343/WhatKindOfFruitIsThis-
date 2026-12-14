package org.firstinspires.ftc.teamcode.subsystems.vision.apriltag;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.LoggingConstants;
import org.firstinspires.ftc.teamcode.subsystems.vision.CameraBaseSubsystem;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;


@Config
public class ApriltagSubsystem extends CameraBaseSubsystem {
    // BIOBUZZ (DECODE) AprilTags are mounted on the moving HIVE. Detections/poses here are
    // camera-to-tag measurements useful for aiming and logging, NOT absolute field localization.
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

    private int counter = 0;

    public ArrayList<Pose2d> poses = new ArrayList<>();

    public ApriltagSubsystem(HardwareMap hardwareMap, int viewId, Telemetry telemetry, String team) {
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
    }

    @Override
    public void periodic() {
        super.periodic();
        ArrayList<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        poses.clear();

        int numDetections = detections == null ? 0 : detections.size();
        telemetry.addData("num detections", numDetections);
        //telemetry.addData("counter", counter);
        //counter++;

        String redAudience = "NA";
        String redScoring = "NA";
        String blueAudience = "NA";
        String blueScoring = "NA";

        double closestRange = 100.0;
        int closestRangeIndex = -1;

        for (int i = 0; i < numDetections; i++) {
            AprilTagDetection detection = detections.get(i);
            if (detection == null) continue;

            // Convert every detection that has a usable pose into a tag-relative Pose2d.
            if (detection.ftcPose != null && detection.distanceUnit != null) {
                poses.add(convertApriltagPoseToPose2d(detection));
            }

            //telemetry.addData("is it a cluster?", detection instanceof AprilTagClusterDetection);

            if (detection.ftcPose != null) {
                double range = detection.ftcPose.range;
                if (closestRangeIndex < 0 || range < closestRange) {
                    closestRange = range;
                    closestRangeIndex = i;
                }
            }
        }

        if (closestRangeIndex >= 0) {
            AprilTagDetection detection = detections.get(closestRangeIndex);
            // Tip detection
            if (detection instanceof AprilTagClusterDetection && detection.ftcPose != null) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                String name = (cluster.metadata != null && cluster.metadata.name != null)
                        ? cluster.metadata.name.toUpperCase()
                        : "";
                double pitch = detection.ftcPose.pitch;

                if (name.equals("RED AUDIENCE")) {
                    redAudience = "" + pitch;
                    if (pitch < 0.0) {
                        redHiveState = true;
                    } else redHiveState = false;
                } else if (name.equals("RED SCORING")) {
                    redScoring = "" + pitch;
                    if (pitch > 0.0) {
                        redHiveState = false;
                    } else redHiveState = true;
                } else if (name.equals("BLUE AUDIENCE")) {
                    blueAudience = "" + pitch;
                    if (pitch > 0.0) {
                        blueHiveState = false;
                    } else blueHiveState = true;
                } else if (name.equals("BLUE SCORING")) {
                    blueScoring = "" + pitch;
                    if (pitch < 0.0) {
                        blueHiveState = true;
                    } else blueHiveState = false;
                }
                telemetry.addData("pitch", pitch);
            }
            else {
                telemetry.addData("pitch", "NA");
            }
        }

        if ("RED".equals(team)) {
            myHiveState = redHiveState;
        }
        else if ("BLUE".equals(team)) {
            myHiveState = blueHiveState;
        }

        //telemetry.addData("redAudience_", redAudience);
        //telemetry.addData("redScoring__", redScoring);
        //telemetry.addData("blueAudience", blueAudience);
        //telemetry.addData("blueScoring_", blueScoring);
    }

    /**
     * Converts an AprilTag detection's ftcPose to a Pose2d (x/y in inches, rotation = yaw).
     * This is a tag-relative camera measurement, not an absolute field pose (BIOBUZZ HIVE tags move).
     */
    public VisionPortal getVisionPortal() {
        return visionPortal;
    }

    public AprilTagProcessor getAprilTagProcessor() {
        return aprilTagProcessor;
    }

    /** Latest detections from the AprilTag processor (may be empty, never null per SDK contract but guarded). */
    public ArrayList<AprilTagDetection> getDetections() {
        ArrayList<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        return detections == null ? new ArrayList<>() : detections;
    }

    /**
     * Converts an AprilTag detection's ftcPose to a Pose2d (x/y in inches, rotation = yaw).
     * This is a tag-relative camera measurement, not an absolute field pose (BIOBUZZ HIVE tags move).
     */
    public static Pose2d convertApriltagPoseToPose2d(AprilTagDetection detection) {
        if (detection == null || detection.ftcPose == null || detection.distanceUnit == null) {
            return new Pose2d();
        }
        return new Pose2d(detection.distanceUnit.toInches(detection.ftcPose.x),
                detection.distanceUnit.toInches(detection.ftcPose.y),
                new Rotation2d(detection.ftcPose.yaw));
    }
}