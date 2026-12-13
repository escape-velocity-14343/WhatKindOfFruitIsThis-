package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.subsystems.vision.tflite.TfliteBallDetector;
import org.firstinspires.ftc.teamcode.subsystems.vision.tflite.TfliteBallProcessor;
import org.firstinspires.ftc.vision.VisionPortal;

import java.io.IOException;
import java.util.List;
import java.util.Locale;

/**
 * TFLite (YOLO26) ball detector smoke test / benchmark.
 *
 * <p>Reports the numbers that matter: camera FPS, detection FPS, and where the time goes.
 * Inference runs on its own thread, so a slow model lowers detection FPS without dragging
 * the camera preview down with it.
 *
 * <p>Put the model in {@code TeamCode/src/main/assets/} and set {@link #ASSET}. Swap in a
 * different export at the field by changing that one line, or tune {@link #THRESHOLD}.
 */
@TeleOp(name = "TFLite Ball Vision Test", group = "Vision")
public class TfliteBallVisionTest extends LinearOpMode {

    public static String CAMERA = "intakeCam";
    public static String ASSET = TfliteBallProcessor.ASSET;
    public static float THRESHOLD = TfliteBallDetector.DEFAULT_CONFIDENCE;
    /** false = boxes always match the frame on screen. true = smooth preview, lagged boxes. */
    public static boolean ASYNC = false;

    private TfliteBallProcessor processor;
    private VisionPortal visionPortal;
    private boolean lastA = false;
    private boolean lastB = false;

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            processor = new TfliteBallProcessor(hardwareMap.appContext, ASSET, 1,
                    TfliteBallProcessor.NUM_THREADS);
        } catch (IOException | IllegalArgumentException e) {
            telemetry.addLine("Could not load TFLite model!");
            telemetry.addLine("Put " + ASSET + " in TeamCode/src/main/assets/");
            telemetry.addLine(e.getMessage());
            telemetry.update();
            return;
        }
        processor.setConfidenceThreshold(THRESHOLD);
        processor.setAsync(ASYNC);

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, CAMERA))
                .setCameraResolution(new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(processor)
                .build();

        try {
            telemetry.addLine("NN detector ready. A = overlay, B = sync/async.");
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                if (gamepad1.a && !lastA) {
                    processor.setDrawOverlay(!processor.isOverlayEnabled());
                }
                lastA = gamepad1.a;
                if (gamepad1.b && !lastB) {
                    processor.setAsync(!processor.isAsync());
                }
                lastB = gamepad1.b;

                telemetry.addData("Model", "%s @ %dpx", ASSET, processor.getInputSize());
                telemetry.addData("Mode", processor.isAsync()
                        ? "async (preview smooth, boxes lag)"
                        : "sync (boxes match frame)");
                telemetry.addData("Camera FPS", "%.1f", visionPortal.getFps());
                telemetry.addData("Detection FPS", "%.1f", processor.getInferenceFps());
                telemetry.addData("Inference", "%.0f ms (cycle %.0f ms)",
                        processor.getLastInferenceMs(), processor.getLastCycleMs());
                telemetry.addData("Detection age", "%.0f ms", processor.getLastDetectionAgeMs());

                List<TfliteBallDetector.Detection> balls = processor.getDetections();
                telemetry.addData("Balls", balls.size());
                TfliteBallDetector.Detection best = processor.getBest();
                if (best != null) {
                    telemetry.addData("Best", String.format(Locale.US, "conf %.2f at (%.0f, %.0f)",
                            best.score, best.cx(), best.cy()));
                    telemetry.addData("Offset from centre",
                            String.format(Locale.US, "%.0f px", best.cx() - 320));
                }
                if (processor.getLastError() != null) {
                    telemetry.addData("Error", processor.getLastError());
                }
                telemetry.update();
            }
        } finally {
            visionPortal.close();
            processor.close();
        }
    }
}
