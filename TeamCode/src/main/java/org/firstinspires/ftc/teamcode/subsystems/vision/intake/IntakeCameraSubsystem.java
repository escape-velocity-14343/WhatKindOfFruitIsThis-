package org.firstinspires.ftc.teamcode.subsystems.vision.intake;

import android.graphics.Color;
import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.firstinspires.ftc.teamcode.SimpleColorPipeline;
import org.firstinspires.ftc.teamcode.VisionPortal.ColorBlobLocatorProcessorMulti;
import org.firstinspires.ftc.teamcode.VisionPortal.ColorRange;
import org.firstinspires.ftc.teamcode.subsystems.pinpoint.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.vision.CameraBaseSubsystem;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.opencv.core.Point;
import org.opencv.core.Scalar;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;

@Config
public class IntakeCameraSubsystem extends CameraBaseSubsystem {
    /*
    private final ColorBlobLocatorProcessorMulti intakeProcessor = new ColorBlobLocatorProcessorMulti(
            new ColorRange(ColorSpace.HSV, new Scalar(255, 255, 255), new Scalar(161, 255, 255)),
            org.firstinspires.ftc.teamcode.VisionPortal.ImageRegion.asImageCoordinates(0, 0, 320, 240),
            ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY,
            Color.rgb(255, 120, 31),
            Color.rgb(255, 255, 255),
            Color.rgb(3, 227, 252)
    );
    */

    private OpenCvCamera opencvCam;
    private SimpleColorPipeline pipeline;

    private double focalLength = 500.0; // focal length in PIXELS

    private Point closestBallCenter;

    private double cameraPitchRAD = Math.PI / 12.0;
    private double cameraHeight = 18.0;

    private double pollenRadius = 1.4;
    private double nectarRadius = 1.8;

    PinpointSubsystem pinpoint;

    public static CameraConfig config = new CameraConfig(
            "intakeCam",
            "IntakeCam",
            false,
            320,
            240,
            VisionPortal.StreamFormat.MJPEG,
            new ProcessorConfig(
                    0,
                    true
            )
    );

    public IntakeCameraSubsystem(HardwareMap hardwareMap, int viewId, PinpointSubsystem pinpoint, Telemetry telemetry) {
        super(hardwareMap, viewId, telemetry, config);

        opencvCam = OpenCvCameraFactory.getInstance().createWebcam(
                hardwareMap.get(WebcamName.class, "intakeCam")  //, cameraMonitorViewId
        );
        pipeline = new SimpleColorPipeline();
        opencvCam.setPipeline(pipeline);

        this.pinpoint = pinpoint;

        //intakeProcessor.addColor(new ColorRange(ColorSpace.HSV, new Scalar(50, 50, 40), new Scalar(95, 255, 255)));
        //intakeProcessor.addColor(new ColorRange(ColorSpace.HSV, new Scalar(126, 50, 50), new Scalar(161, 255, 255)));
        //intakeProcessor.addFilter(new ColorBlobLocatorProcessor.BlobFilter(ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA, 500, 1000000));

        //buildVisionPortal(intakeProcessor);
    }

    @Override
    public void periodic() {
        super.periodic();

        closestBallCenter = pipeline.getLargestBallCenter();
    }

    public Pose2d getBallPose() {
        double horizontalAngle = Math.atan(closestBallCenter.x/focalLength); // yaw
        double verticalAngle = Math.atan(closestBallCenter.y/focalLength); // pitch

        double pitch = cameraPitchRAD + verticalAngle;
        double yaw = horizontalAngle;

        // x, y, and z directions
        double dirX = Math.cos(pitch) * Math.cos(-yaw);
        double dirY = Math.cos(pitch) * Math.sin(-yaw);
        double dirZ = -Math.sin(pitch);

        // time ig
        double t = (pollenRadius - cameraHeight) / dirZ;

        double offsetX = dirX * t;
        double offsetY = dirY * t;

        Pose2d robotPose = pinpoint.getPose();
        double robotX = robotPose.getX();
        double robotY = robotPose.getY();
        double robotHeading = robotPose.getHeading();

        double x = robotX + (offsetX * Math.cos(robotHeading)) - (offsetY * Math.sin(robotHeading));
        double y = robotY + (offsetX * Math.sin(robotHeading)) + (offsetY * Math.cos(robotHeading));

        return new Pose2d(x, y, new Rotation2d(0));
    }
}
