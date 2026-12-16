package org.firstinspires.ftc.teamcode;

import android.util.Size;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.subsystems.vision.detr.RfDetrProcessor;
import org.firstinspires.ftc.vision.VisionPortal;

/**
 * Minimal RF-DETR ONNX smoke test.
 *
 * <p>Before running, put an exported RF-DETR ONNX model in
 * {@code TeamCode/src/main/assets/rfdetr.onnx} and (optionally) a newline-separated class
 * list in {@code TeamCode/src/main/assets/labels.txt}.
 */
@TeleOp(name = "RF-DETR Vision Test", group = "Vision")
public class RfDetrVisionTest extends LinearOpMode {

    public static String CAMERA = "intakeCam";
    public static String MODEL_ASSET = "rfdetr.onnx";
    public static String LABELS_ASSET = "labels.txt";
    public static float THRESHOLD = 0.5f;
    public static boolean ASYNC = false;
    public static boolean USE_NNAPI = false;
    public static int NUM_THREADS = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        RfDetrProcessor detector;
        try {
            detector = new RfDetrProcessor.Builder(hardwareMap.appContext)
                    .setModelAsset(MODEL_ASSET)
                    .setLabelsAsset(LABELS_ASSET)
                    .setThreshold(THRESHOLD)
                    .setAsync(ASYNC)
                    .setUseNnapi(USE_NNAPI)
                    .setNumThreads(NUM_THREADS)
                    .build();
        } catch (IllegalStateException e) {
            telemetry.addLine("Could not load RF-DETR model!");
            telemetry.addLine("Put " + MODEL_ASSET + " in TeamCode/src/main/assets/");
            telemetry.addLine(e.getMessage());
            telemetry.update();
            return;
        }

        VisionPortal portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, CAMERA))
                .setCameraResolution(new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(detector)
                .build();

        try {
            while (!isStopRequested() && portal.getCameraState() != VisionPortal.CameraState.STREAMING) {
                telemetry.addLine("Waiting for camera: " + portal.getCameraState());
                telemetry.update();
            }

            waitForStart();

            while (opModeIsActive()) {
                telemetry.addData("Camera FPS", portal.getFps());
                telemetry.addData("Inference (ms)", detector.getLastInferenceMs());
                telemetry.addData("Input size", detector.getInputSize());
                telemetry.addData("Outputs", detector.getOutputNames());
                telemetry.addData("Detections", detector.getDetections().size());

                RfDetrProcessor.Detection best = detector.getBestDetection();
                if (best != null) {
                    telemetry.addData("Best", best.toString());
                }
                if (detector.getLastError() != null) {
                    telemetry.addData("Error", detector.getLastError());
                }

                telemetry.update();
            }
        } finally {
            portal.close();
            detector.close();
        }
    }
}
