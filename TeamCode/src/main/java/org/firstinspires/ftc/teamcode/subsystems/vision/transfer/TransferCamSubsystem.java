package org.firstinspires.ftc.teamcode.subsystems.vision.transfer;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.subsystems.vision.BallDetection;
import org.firstinspires.ftc.teamcode.subsystems.vision.CameraBaseSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.SimpleBlobPipeline;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;

import java.util.ArrayList;
import java.util.Comparator;

public class TransferCamSubsystem extends SubsystemBase {
    private OpenCvCamera webcam;
    private SimpleBlobPipeline pipeline;

    private Telemetry telemetry;

    private ArrayList<BallDetection> detections;

    public TransferCamSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        webcam = OpenCvCameraFactory.getInstance().createWebcam(
                hardwareMap.get(WebcamName.class, "Webcam 1")  //, cameraMonitorViewId
        );

        pipeline = new SimpleBlobPipeline();
        webcam.setPipeline(pipeline);

        webcam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
            @Override
            public void onOpened() {
                webcam.startStreaming(640, 480, OpenCvCameraRotation.UPRIGHT);
            }

            @Override
            public void onError(int errorCode) {
                telemetry.addData("Error opening camera", errorCode);
                telemetry.update();
            }
        });

        this.telemetry = telemetry;
        this.telemetry.addData("Status", "Initialized");
    }

    @Override
    public void periodic() {
        detections = pipeline.getDetectedBalls();
        detections.sort(Comparator.comparingDouble(item -> item.getCenter().y));

        telemetry.update();
    }

    public ArrayList<Boolean> getIsPollenSequence() { // returns sequence of balls based on if they are pollen
        ArrayList<Boolean> output = new ArrayList<Boolean>();
        for (BallDetection ballDetection : detections) {
            if (ballDetection.getColor().equals("YELLOW")) {
                output.add(true);
            }
            else {
                output.add(false);
            }
        }
        return output;
    }
}
