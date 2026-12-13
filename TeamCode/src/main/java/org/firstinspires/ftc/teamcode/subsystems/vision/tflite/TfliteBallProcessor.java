package org.firstinspires.ftc.teamcode.subsystems.vision.tflite;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.util.Log;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;

import java.io.IOException;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * VisionProcessor wrapper around {@link TfliteBallDetector}.
 *
 * <p><b>Synchronous by default.</b> In that mode every frame is detected on the camera
 * thread, so the overlay always belongs to the frame you are looking at, and the camera runs
 * at the detection rate (a slow model means a slow preview).
 *
 * <p>With {@link #setAsync(boolean) setAsync(true)} inference moves to a background thread:
 * the preview keeps its full frame rate, but detections come from a frame up to one
 * inference old, so boxes trail moving objects. Use
 * {@link #getLastDetectionAgeMs()} to compensate in control code rather than eyeballing it.
 *
 * <p>Usage:
 * <pre>
 * TfliteBallProcessor processor = new TfliteBallProcessor(hardwareMap.appContext);
 * VisionPortal portal = new VisionPortal.Builder()
 *         .setCamera(hardwareMap.get(WebcamName.class, "intakeCam"))
 *         .setCameraResolution(new Size(640, 480))
 *         .addProcessor(processor)
 *         .build();
 * </pre>
 */
public class TfliteBallProcessor implements VisionProcessor, AutoCloseable {

    private static final String TAG = "TfliteBallProcessor";

    public static final String ASSET = "balls_int8_160.tflite";
    public static final int NUM_CLASSES = 1;
    public static final int NUM_THREADS = 4;

    private final TfliteBallDetector detector;

    private final Object lock = new Object();
    private final Object detectLock = new Object();
    private final ArrayDeque<Mat> matPool = new ArrayDeque<>();  // guarded by lock
    private Mat readyFrame;                                      // guarded by lock
    private long readyFrameNanos;                                // guarded by lock
    private boolean closed;                                      // guarded by lock
    private Thread worker;

    private volatile List<TfliteBallDetector.Detection> detections = new ArrayList<>();
    private volatile boolean drawOverlay = true;
    // Aligned overlay by default: the boxes always match the frame on screen.
    private volatile boolean async = false;
    private volatile float lastInferenceMs;
    private volatile float lastCycleMs;
    private volatile float lastDetectionAgeMs;
    private volatile float inferenceFps;
    private volatile String lastError;

    public TfliteBallProcessor(Context context) throws IOException {
        this(context, ASSET, NUM_CLASSES, NUM_THREADS);
    }

    public TfliteBallProcessor(Context context, String assetName, int numClasses, int numThreads)
            throws IOException {
        detector = new TfliteBallDetector(context, assetName, numClasses, numThreads);
        worker = new Thread(this::workerLoop, "tflite-ball-worker");
        worker.setDaemon(true);
        worker.setPriority(Thread.NORM_PRIORITY);
        worker.start();
    }

    public List<TfliteBallDetector.Detection> getDetections() {
        return new ArrayList<>(detections);
    }

    public TfliteBallDetector.Detection getBest() {
        List<TfliteBallDetector.Detection> d = detections;
        if (d.isEmpty()) return null;
        TfliteBallDetector.Detection best = d.get(0);
        for (TfliteBallDetector.Detection x : d) if (x.score > best.score) best = x;
        return best;
    }

    /** Detections per second the detector is actually achieving. */
    public float getInferenceFps() {
        return inferenceFps;
    }

    public float getLastInferenceMs() {
        return lastInferenceMs;
    }

    /** Full detect() cost (preprocess + inference + decode) for the last processed frame. */
    public float getLastCycleMs() {
        return lastCycleMs;
    }

    /**
     * Age of the current detections when they were published: how long ago the frame they
     * were computed from was handed over. In sync mode this is just the detect cost; in
     * async mode it includes the wait behind a running inference, which is the amount the
     * overlay lags the live preview.
     */
    public float getLastDetectionAgeMs() {
        return lastDetectionAgeMs;
    }

    public String getLastError() {
        return lastError;
    }

    public int getInputSize() {
        return detector.getInputWidth();
    }

    public void setConfidenceThreshold(float threshold) {
        detector.setConfidenceThreshold(threshold);
    }

    public void setDrawOverlay(boolean enabled) {
        drawOverlay = enabled;
    }

    public boolean isOverlayEnabled() {
        return drawOverlay;
    }

    public void setAsync(boolean enabled) {
        async = enabled;
    }

    public boolean isAsync() {
        return async;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        if (async) {
            synchronized (lock) {
                if (closed || readyFrame != null) return null;   // detector still busy: drop
                Mat slot = matPool.poll();
                if (slot == null) slot = new Mat();
                frame.copyTo(slot);
                readyFrame = slot;
                readyFrameNanos = System.nanoTime();
                lock.notifyAll();
            }
            return null;
        }

        synchronized (detectLock) {
            if (closed) return null;
            long t0 = System.nanoTime();
            List<TfliteBallDetector.Detection> found = detector.detect(frame);
            float cycleMs = (System.nanoTime() - t0) / 1_000_000f;
            publish(found, cycleMs, detector.getLastInferenceMs(), cycleMs);
        }
        return null;
    }

    private void workerLoop() {
        while (true) {
            Mat frame;
            long handedOffNanos;
            synchronized (lock) {
                while (readyFrame == null && !closed) {
                    try {
                        lock.wait();
                    } catch (InterruptedException e) {
                        Thread.currentThread().interrupt();
                        return;
                    }
                }
                if (closed) return;
                frame = readyFrame;
                handedOffNanos = readyFrameNanos;
                readyFrame = null;
            }

            try {
                List<TfliteBallDetector.Detection> found;
                long t0 = System.nanoTime();
                synchronized (detectLock) {
                    found = detector.detect(frame);
                }
                float cycleMs = (System.nanoTime() - t0) / 1_000_000f;
                float ageMs = (System.nanoTime() - handedOffNanos) / 1_000_000f;
                publish(found, cycleMs, detector.getLastInferenceMs(), ageMs);
            } catch (RuntimeException e) {
                lastError = e.toString();
                Log.e(TAG, "TFLite inference failed", e);
            } finally {
                synchronized (lock) {
                    if (matPool.size() < 2) matPool.add(frame);
                    else frame.release();
                }
            }
        }
    }

    private void publish(List<TfliteBallDetector.Detection> found, float cycleMs,
                         float inferenceMs, float ageMs) {
        float fps = cycleMs > 0f ? 1000f / cycleMs : 0f;
        // Smooth the readout; single-frame timings are noisy.
        inferenceFps = inferenceFps == 0f ? fps : inferenceFps * 0.8f + fps * 0.2f;
        lastCycleMs = cycleMs;
        lastInferenceMs = inferenceMs;
        lastDetectionAgeMs = ageMs;
        detections = found;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity,
                            Object userContext) {
        if (!drawOverlay) return;
        Paint paint = new Paint();
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(Math.max(2f, 2f * scaleCanvasDensity));
        paint.setColor(Color.GREEN);
        paint.setTextSize(18f * scaleCanvasDensity);
        List<TfliteBallDetector.Detection> current = detections;
        for (TfliteBallDetector.Detection d : current) {
            canvas.drawRect(d.x1 * scaleBmpPxToCanvasPx,
                    d.y1 * scaleBmpPxToCanvasPx,
                    d.x2 * scaleBmpPxToCanvasPx,
                    d.y2 * scaleBmpPxToCanvasPx, paint);
            canvas.drawText(String.format(Locale.US, "%.2f", d.score),
                    d.x1 * scaleBmpPxToCanvasPx,
                    d.y1 * scaleBmpPxToCanvasPx - 4f * scaleCanvasDensity, paint);
        }
        paint.setStyle(Paint.Style.FILL);
        paint.setColor(Color.YELLOW);
        paint.setTextSize(20f * scaleCanvasDensity);
        String mode = async
                ? String.format(Locale.US, "async, lag %.0f ms", lastDetectionAgeMs)
                : "sync";
        canvas.drawText(String.format(Locale.US, "NN %d @ %.1f fps (%s)",
                        current.size(), inferenceFps, mode),
                10f * scaleCanvasDensity, 26f * scaleCanvasDensity, paint);
    }

    @Override
    public void close() {
        Thread t;
        synchronized (lock) {
            closed = true;
            if (readyFrame != null) {
                matPool.add(readyFrame);
                readyFrame = null;
            }
            lock.notifyAll();
            t = worker;
        }
        boolean stopped = true;
        if (t != null) {
            try {
                // Inference is bounded (~0.5 s worst case); give it room to finish.
                t.join(5000);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
            stopped = !t.isAlive();
        }
        synchronized (lock) {
            for (Mat m : matPool) m.release();
            matPool.clear();
        }
        // Closing the interpreter while the worker is still inside run() would crash the VM.
        if (stopped) {
            detector.close();
        } else {
            Log.w(TAG, "Inference still running; leaving the interpreter open");
        }
    }
}
