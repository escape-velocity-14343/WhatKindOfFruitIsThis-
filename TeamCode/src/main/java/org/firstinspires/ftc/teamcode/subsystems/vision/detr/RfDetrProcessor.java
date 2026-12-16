package org.firstinspires.ftc.teamcode.subsystems.vision.detr;

import android.content.Context;
import android.content.res.AssetFileDescriptor;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.os.SystemClock;
import android.util.Log;

import ai.onnxruntime.NodeInfo;
import ai.onnxruntime.OnnxTensor;
import ai.onnxruntime.OnnxValue;
import ai.onnxruntime.OrtEnvironment;
import ai.onnxruntime.OrtException;
import ai.onnxruntime.OrtSession;
import ai.onnxruntime.TensorInfo;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;

/**
 * Vision processor that runs a Roboflow RF-DETR model exported to ONNX and exposes the
 * resulting detections to the rest of the robot code.
 *
 * <p>This mirrors RF-DETR's own ONNX inference reference (see
 * https://rfdetr.roboflow.com/latest/exports/onnx/):
 * <ul>
 *     <li>input: {@code [1, 3, H, W]} float32 NCHW, RGB, resized (bilinear) to the model's
 *     input size and normalised with ImageNet mean/std;</li>
 *     <li>outputs: {@code dets} = raw boxes {@code [1, Q, 4]} as normalised {@code cxcywh},
 *     and {@code labels} = raw logits {@code [1, Q, numClasses + 1]}.</li>
 * </ul>
 *
 * <p>The model and labels are loaded from the TeamCode {@code assets} folder, e.g.
 * {@code src/main/assets/rfdetr.onnx} and {@code src/main/assets/labels.txt}. Large models are
 * copied once to app-private storage and memory-mapped by ONNX Runtime, which avoids holding a
 * 100+ MB model in the Java heap.
 *
 * <p>Example:
 * <pre>{@code
 * RfDetrProcessor processor = new RfDetrProcessor.Builder(hardwareMap.appContext)
 *         .setModelAsset("rfdetr.onnx")
 *         .setLabelsAsset("labels.txt")   // one class name per line, starting at class 0
 *         .setThreshold(0.5f)
 *         .build();
 * }</pre>
 */
public class RfDetrProcessor implements VisionProcessor, AutoCloseable {

    private static final String TAG = "RfDetr";

    // ImageNet statistics, matching RF-DETR's preprocessing.
    private static final float[] MEAN = {0.485f, 0.456f, 0.406f};
    private static final float[] STD = {0.229f, 0.224f, 0.225f};

    // 256-entry normalisation lookup tables, built once.
    private static final float[] LUT_R = new float[256];
    private static final float[] LUT_G = new float[256];
    private static final float[] LUT_B = new float[256];

    static {
        for (int value = 0; value < 256; value++) {
            float f = value / 255f;
            LUT_R[value] = (f - MEAN[0]) / STD[0];
            LUT_G[value] = (f - MEAN[1]) / STD[1];
            LUT_B[value] = (f - MEAN[2]) / STD[2];
        }
    }

    private static final int[] CLASS_COLORS = {
            Color.rgb(255, 120, 31),
            Color.rgb(3, 227, 252),
            Color.rgb(124, 252, 0),
            Color.rgb(255, 64, 160),
            Color.rgb(255, 215, 0),
            Color.rgb(160, 120, 255),
    };

    /** One decoded detection, in the pixel coordinates of the camera frame. */
    public static class Detection {
        public final float left, top, right, bottom;
        public final int classId;
        public final String label;
        public final float confidence;

        public Detection(float left, float top, float right, float bottom,
                         int classId, String label, float confidence) {
            this.left = left;
            this.top = top;
            this.right = right;
            this.bottom = bottom;
            this.classId = classId;
            this.label = label;
            this.confidence = confidence;
        }

        public float getCenterX() {
            return (left + right) * 0.5f;
        }

        public float getCenterY() {
            return (top + bottom) * 0.5f;
        }

        public float getWidth() {
            return right - left;
        }

        public float getHeight() {
            return bottom - top;
        }

        @Override
        public String toString() {
            return String.format(Locale.US, "%s %.2f [%.0f, %.0f, %.0f, %.0f]",
                    label, confidence, left, top, right, bottom);
        }
    }

    /** Optional callback, invoked on the vision/inference thread when new detections arrive. */
    public interface Listener {
        void onDetections(List<Detection> detections);
    }

    public static class Builder {
        private final Context context;
        private String modelAsset = "rfdetr.onnx";
        private File modelFile = null;
        private String labelsAsset = null;
        private String[] labels = null;
        private float threshold = 0.5f;
        private Integer backgroundClassId = null;
        private int maxDetections = 100;
        private long minInferenceIntervalMs = 0;
        private boolean draw = true;
        private boolean async = false;
        private boolean useNnapi = false;
        private int numThreads = 0;
        private int inputSizeOverride = 0;
        private Listener listener = null;

        public Builder(Context context) {
            this.context = context.getApplicationContext();
        }

        /** Path under {@code src/main/assets/} to the exported {@code .onnx} file. */
        public Builder setModelAsset(String modelAsset) {
            this.modelAsset = modelAsset;
            return this;
        }

        /** Absolute path to an ONNX file already on the device. Takes priority over the asset. */
        public Builder setModelFile(File modelFile) {
            this.modelFile = modelFile;
            return this;
        }

        /** Path under {@code src/main/assets/} to a newline-separated list of class names. */
        public Builder setLabelsAsset(String labelsAsset) {
            this.labelsAsset = labelsAsset;
            return this;
        }

        /** Class names indexed by class id. Ignored when {@link #setLabelsAsset} is set. */
        public Builder setLabels(String[] labels) {
            this.labels = labels;
            return this;
        }

        /** Minimum sigmoid confidence for a detection to be reported. */
        public Builder setThreshold(float threshold) {
            this.threshold = threshold;
            return this;
        }

        /**
         * Logit slot treated as background and skipped. `null` (the default) auto-detects:
         * the last slot, except for the 91-slot official COCO export where every slot is kept.
         * Pass {@code Integer.MIN_VALUE} to keep every slot explicitly.
         */
        public Builder setBackgroundClassId(Integer backgroundClassId) {
            this.backgroundClassId = backgroundClassId;
            return this;
        }

        /** Maximum number of detections returned per frame (highest confidence first). */
        public Builder setMaxDetections(int maxDetections) {
            this.maxDetections = maxDetections;
            return this;
        }

        /** Skip inference for frames arriving sooner than this. {@code 0} runs on every frame. */
        public Builder setMinInferenceIntervalMs(long minInferenceIntervalMs) {
            this.minInferenceIntervalMs = minInferenceIntervalMs;
            return this;
        }

        /** Whether to draw boxes and labels over the live view. */
        public Builder setDraw(boolean draw) {
            this.draw = draw;
            return this;
        }

        /**
         * Run inference on a background thread and always process the newest frame, so a slow
         * model does not stall the camera portal. Detections then lag by at most one inference.
         * Default is {@code false} (synchronous, freshest detections).
         */
        public Builder setAsync(boolean async) {
            this.async = async;
            return this;
        }

        /**
         * Try the NNAPI execution provider first, falling back to CPU if the session cannot be
         * created. NNAPI helps on some phones but is often slower for transformer models.
         */
        public Builder setUseNnapi(boolean useNnapi) {
            this.useNnapi = useNnapi;
            return this;
        }

        /** ONNX Runtime intra-op thread count. {@code 0} lets ONNX Runtime choose. */
        public Builder setNumThreads(int numThreads) {
            this.numThreads = numThreads;
            return this;
        }

        /** Fallback input size if the model's input shape is dynamic. */
        public Builder setInputSize(int inputSize) {
            this.inputSizeOverride = inputSize;
            return this;
        }

        public Builder setListener(Listener listener) {
            this.listener = listener;
            return this;
        }

        public RfDetrProcessor build() {
            return new RfDetrProcessor(this);
        }
    }

    private final Context context;
    private final float threshold;
    private final Integer configuredBackgroundClassId;
    private final int maxDetections;
    private final long minInferenceIntervalMs;
    private final boolean draw;
    private final boolean async;
    private final Listener listener;
    private final String[] labels;
    private final long[] inputShape;

    private final OrtEnvironment environment;
    private final Object sessionLock = new Object();
    private OrtSession session;
    private String inputName;
    private int inputSize;

    // Preprocessing scratch, reused every frame.
    private final Mat resized = new Mat();
    private final Mat converted = new Mat();
    private byte[] pixelBytes;
    private final FloatBuffer inputBuffer;

    private int frameWidth = 0;
    private int frameHeight = 0;

    private volatile List<Detection> detections = Collections.emptyList();
    private volatile float lastInferenceMs = 0f;
    private volatile String lastError = null;
    private long lastInferenceClockMs = 0;

    // Optional async inference.
    private ExecutorService inferenceExecutor = null;
    private final Object pendingLock = new Object();
    private Mat pendingFrame = null;
    private boolean inferenceScheduled = false;
    private volatile boolean closed = false;

    private final Paint boxPaint = new Paint();
    private final Paint textPaint = new Paint();

    private RfDetrProcessor(Builder builder) {
        this.context = builder.context;
        this.threshold = builder.threshold;
        this.configuredBackgroundClassId = builder.backgroundClassId;
        this.maxDetections = builder.maxDetections;
        this.minInferenceIntervalMs = builder.minInferenceIntervalMs;
        this.draw = builder.draw;
        this.async = builder.async;
        this.listener = builder.listener;
        this.labels = loadLabels(builder);

        boxPaint.setStyle(Paint.Style.STROKE);
        boxPaint.setAntiAlias(true);

        textPaint.setColor(Color.WHITE);
        textPaint.setAntiAlias(true);

        File modelFile = resolveModelFile(builder);

        try {
            environment = OrtEnvironment.getEnvironment();
            session = createSession(modelFile, builder);
        } catch (OrtException e) {
            throw new IllegalStateException("Failed to load RF-DETR model '" + modelFile
                    + "'. Put the exported .onnx file in TeamCode/src/main/assets/.", e);
        }

        try {
            Map<String, NodeInfo> inputInfo = session.getInputInfo();
            if (inputInfo.isEmpty()) {
                throw new IllegalStateException("RF-DETR model has no inputs.");
            }
            inputName = inputInfo.keySet().iterator().next();
            TensorInfo tensorInfo = (TensorInfo) inputInfo.get(inputName).getInfo();

            long[] modelShape = tensorInfo.getShape();
            if (builder.inputSizeOverride > 0) {
                inputSize = builder.inputSizeOverride;
            } else if (modelShape.length == 4 && modelShape[2] > 0 && modelShape[3] > 0) {
                // NCHW
                inputSize = (int) modelShape[3];
            } else {
                throw new IllegalStateException(
                        "Could not infer input size from model input shape. "
                                + "Call Builder.setInputSize(...).");
            }
            if (modelShape.length == 4 && modelShape[1] > 0 && modelShape[1] != 3) {
                throw new IllegalStateException(
                        "Expected a 3-channel RF-DETR input, but the model has "
                                + modelShape[1] + " channels.");
            }
        } catch (OrtException e) {
            close();
            throw new IllegalStateException("Failed to inspect RF-DETR model inputs.", e);
        } catch (RuntimeException e) {
            close();
            throw e;
        }

        inputShape = new long[]{1, 3, inputSize, inputSize};
        pixelBytes = new byte[inputSize * inputSize * 3];
        inputBuffer = ByteBuffer.allocateDirect(3 * inputSize * inputSize * 4)
                .order(ByteOrder.nativeOrder())
                .asFloatBuffer();

        if (async) {
            inferenceExecutor = Executors.newSingleThreadExecutor(runnable -> {
                Thread thread = new Thread(runnable, "RfDetrInference");
                thread.setDaemon(true);
                return thread;
            });
        }

        Log.i(TAG, "Loaded " + modelFile.getName()
                + " input=" + inputName + " size=" + inputSize
                + " outputs=" + session.getOutputNames()
                + (async ? " async" : " sync"));
    }

    private OrtSession createSession(File modelFile, Builder builder) throws OrtException {
        try {
            return createSession(modelFile, builder, builder.useNnapi);
        } catch (OrtException e) {
            if (!builder.useNnapi) {
                throw e;
            }
            Log.w(TAG, "NNAPI session creation failed, falling back to CPU", e);
            return createSession(modelFile, builder, false);
        }
    }

    private OrtSession createSession(File modelFile, Builder builder, boolean nnapi) throws OrtException {
        try (OrtSession.SessionOptions options = new OrtSession.SessionOptions()) {
            options.setOptimizationLevel(OrtSession.SessionOptions.OptLevel.ALL_OPT);
            options.setExecutionMode(OrtSession.SessionOptions.ExecutionMode.SEQUENTIAL);
            options.setInterOpNumThreads(1);
            if (builder.numThreads > 0) {
                options.setIntraOpNumThreads(builder.numThreads);
            }
            // Do not busy-spin between frames; this frees CPU for the rest of the robot code.
            try {
                options.addConfigEntry("session.intra_op.allow_spinning", "0");
                options.addConfigEntry("session.inter_op.allow_spinning", "0");
            } catch (OrtException e) {
                Log.w(TAG, "Could not disable ONNX Runtime thread spinning", e);
            }
            if (nnapi) {
                options.addNnapi();
            }
            return environment.createSession(modelFile.getAbsolutePath(), options);
        }
    }

    /**
     * Copy the model out of the APK once (streamed, not into a byte[]), then let ONNX Runtime
     * open it by path so the weights are mmap'd instead of living on the Java heap.
     */
    private File resolveModelFile(Builder builder) {
        if (builder.modelFile != null) {
            if (!builder.modelFile.isFile()) {
                throw new IllegalStateException("Model file does not exist: " + builder.modelFile);
            }
            return builder.modelFile;
        }

        File directory = new File(context.getFilesDir(), "rfdetr-models");
        if (!directory.isDirectory() && !directory.mkdirs()) {
            throw new IllegalStateException("Could not create model directory " + directory);
        }

        String assetName = new File(builder.modelAsset).getName();
        if (assetName.isEmpty()) {
            assetName = "model.onnx";
        }
        File target = new File(directory,
                Integer.toHexString(builder.modelAsset.hashCode()) + "-" + assetName);

        long assetLength = -1;
        try (AssetFileDescriptor descriptor = context.getAssets().openFd(builder.modelAsset)) {
            assetLength = descriptor.getLength();
        } catch (IOException ignored) {
            // Compressed asset or no file descriptor; fall back to a streamed copy check.
        }
        if (target.isFile() && (assetLength < 0 || target.length() == assetLength)) {
            return target;
        }

        File temporary = new File(directory, target.getName() + ".part");
        try (InputStream input = context.getAssets().open(builder.modelAsset);
             OutputStream output = new FileOutputStream(temporary)) {
            byte[] buffer = new byte[64 * 1024];
            int read;
            while ((read = input.read(buffer)) != -1) {
                output.write(buffer, 0, read);
            }
        } catch (IOException e) {
            //noinspection ResultOfMethodCallIgnored
            temporary.delete();
            throw new IllegalStateException("Could not read model asset '" + builder.modelAsset
                    + "'. Put the exported .onnx file in TeamCode/src/main/assets/.", e);
        }

        //noinspection ResultOfMethodCallIgnored
        target.delete();
        if (!temporary.renameTo(target)) {
            //noinspection ResultOfMethodCallIgnored
            temporary.delete();
            throw new IllegalStateException("Could not install model to " + target);
        }
        return target;
    }

    private String[] loadLabels(Builder builder) {
        if (builder.labels != null) {
            return builder.labels;
        }
        if (builder.labelsAsset == null) {
            return new String[0];
        }
        try {
            String text = readAssetAsString(builder.labelsAsset);
            String[] lines = text.split("\\r?\\n");
            List<String> names = new ArrayList<>();
            for (String line : lines) {
                String trimmed = line.trim();
                if (!trimmed.isEmpty()) {
                    names.add(trimmed);
                }
            }
            return names.toArray(new String[0]);
        } catch (IOException e) {
            Log.w(TAG, "Could not read labels asset '" + builder.labelsAsset
                    + "', falling back to class ids", e);
            return new String[0];
        }
    }

    private String readAssetAsString(String path) throws IOException {
        try (InputStream stream = context.getAssets().open(path)) {
            java.io.ByteArrayOutputStream out = new java.io.ByteArrayOutputStream();
            byte[] buffer = new byte[16 * 1024];
            int read;
            while ((read = stream.read(buffer)) != -1) {
                out.write(buffer, 0, read);
            }
            return new String(out.toByteArray(), StandardCharsets.UTF_8);
        }
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        frameWidth = width;
        frameHeight = height;
        Log.i(TAG, "init " + width + "x" + height);
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        if (!async) {
            long now = SystemClock.elapsedRealtime();
            if (minInferenceIntervalMs > 0 && lastInferenceClockMs != 0
                    && now - lastInferenceClockMs < minInferenceIntervalMs) {
                return detections;
            }
            lastInferenceClockMs = now;

            if (frameWidth <= 0 || frameHeight <= 0) {
                frameWidth = frame.width();
                frameHeight = frame.height();
            }

            try {
                detections = Collections.unmodifiableList(infer(frame));
                lastError = null;
                if (listener != null) {
                    listener.onDetections(detections);
                }
            } catch (OrtException | RuntimeException e) {
                lastError = e.toString();
                Log.e(TAG, "RF-DETR inference failed", e);
            }
            return detections;
        }

        long now = SystemClock.elapsedRealtime();
        if (minInferenceIntervalMs > 0 && lastInferenceClockMs != 0
                && now - lastInferenceClockMs < minInferenceIntervalMs) {
            return detections;
        }
        lastInferenceClockMs = now;

        if (frameWidth <= 0 || frameHeight <= 0) {
            frameWidth = frame.width();
            frameHeight = frame.height();
        }

        synchronized (pendingLock) {
            if (closed) {
                return detections;
            }
            if (pendingFrame == null) {
                pendingFrame = new Mat();
            }
            frame.copyTo(pendingFrame);
            if (!inferenceScheduled) {
                inferenceScheduled = true;
                inferenceExecutor.execute(this::runAsyncInference);
            }
        }
        return detections;
    }

    private void runAsyncInference() {
        while (true) {
            Mat frame;
            synchronized (pendingLock) {
                frame = pendingFrame;
                pendingFrame = null;
                if (frame == null || closed) {
                    if (frame != null) {
                        frame.release();
                    }
                    inferenceScheduled = false;
                    return;
                }
            }

            try {
                detections = Collections.unmodifiableList(infer(frame));
                lastError = null;
                if (listener != null) {
                    listener.onDetections(detections);
                }
            } catch (OrtException | RuntimeException e) {
                lastError = e.toString();
                Log.e(TAG, "RF-DETR inference failed", e);
            } finally {
                frame.release();
            }
        }
    }

    private synchronized List<Detection> infer(Mat frame) throws OrtException {
        if (session == null) {
            throw new IllegalStateException("RF-DETR processor is closed");
        }

        long startNs = System.nanoTime();

        Mat rgb = frame;
        if (frame.channels() == 4) {
            Imgproc.cvtColor(frame, converted, Imgproc.COLOR_RGBA2RGB);
            rgb = converted;
        } else if (frame.channels() == 1) {
            Imgproc.cvtColor(frame, converted, Imgproc.COLOR_GRAY2RGB);
            rgb = converted;
        } else if (frame.channels() != 3) {
            throw new IllegalStateException("Unsupported frame channel count: " + frame.channels());
        }

        Imgproc.resize(rgb, resized, new Size(inputSize, inputSize), 0, 0, Imgproc.INTER_LINEAR);
        resized.get(0, 0, pixelBytes);

        int plane = inputSize * inputSize;
        for (int i = 0; i < plane; i++) {
            inputBuffer.put(i, LUT_R[pixelBytes[i * 3] & 0xFF]);
            inputBuffer.put(plane + i, LUT_G[pixelBytes[i * 3 + 1] & 0xFF]);
            inputBuffer.put(2 * plane + i, LUT_B[pixelBytes[i * 3 + 2] & 0xFF]);
        }
        inputBuffer.position(0);
        inputBuffer.limit(3 * plane);

        OnnxTensor inputTensor = OnnxTensor.createTensor(environment, inputBuffer, inputShape);
        try (OrtSession.Result result = runSession(inputTensor)) {
            List<Detection> decoded = decode(result);
            lastInferenceMs = (System.nanoTime() - startNs) / 1_000_000f;
            return decoded;
        } finally {
            inputTensor.close();
        }
    }

    private OrtSession.Result runSession(OnnxTensor inputTensor) throws OrtException {
        synchronized (sessionLock) {
            if (session == null) {
                throw new IllegalStateException("RF-DETR processor is closed");
            }
            return session.run(Collections.singletonMap(inputName, inputTensor));
        }
    }

    private List<Detection> decode(OrtSession.Result result) throws OrtException {
        int outputCount = result.size();
        if (outputCount < 2) {
            throw new IllegalStateException("RF-DETR model must output both 'dets' and 'labels'.");
        }

        int boxesIndex = -1;
        int logitsIndex = -1;
        int index = 0;
        for (Map.Entry<String, OnnxValue> entry : result) {
            String name = entry.getKey().toLowerCase(Locale.US);
            if (boxesIndex < 0 && name.contains("dets")) {
                boxesIndex = index;
            } else if (logitsIndex < 0 && name.contains("labels")) {
                logitsIndex = index;
            }
            index++;
        }
        // Fallback to the exported positional order: 0 = dets (boxes), 1 = labels (logits).
        if (boxesIndex < 0) boxesIndex = 0;
        if (logitsIndex < 0) logitsIndex = 1;

        OnnxTensor boxesTensor = (OnnxTensor) result.get(boxesIndex);
        OnnxTensor logitsTensor = (OnnxTensor) result.get(logitsIndex);

        long[] boxShape = boxesTensor.getInfo().getShape();
        long[] logitShape = logitsTensor.getInfo().getShape();
        if (boxShape.length != 3 || logitShape.length != 3) {
            throw new IllegalStateException("Unexpected RF-DETR output shapes: "
                    + java.util.Arrays.toString(boxShape) + " and "
                    + java.util.Arrays.toString(logitShape));
        }

        int queries = (int) Math.min(boxShape[1], logitShape[1]);
        int numSlots = (int) logitShape[2];

        FloatBuffer boxes = boxesTensor.getFloatBuffer();
        FloatBuffer logits = logitsTensor.getFloatBuffer();
        if (boxes == null || logits == null) {
            throw new IllegalStateException("RF-DETR outputs must be float tensors.");
        }

        int background = resolveBackgroundSlot(numSlots);

        List<Detection> found = new ArrayList<>(Math.min(queries, maxDetections));
        for (int q = 0; q < queries; q++) {
            int bestClass = -1;
            float bestLogit = -Float.MAX_VALUE;
            int logitOffset = q * numSlots;
            for (int c = 0; c < numSlots; c++) {
                if (c == background) {
                    continue;
                }
                float logit = logits.get(logitOffset + c);
                if (logit > bestLogit) {
                    bestLogit = logit;
                    bestClass = c;
                }
            }
            if (bestClass < 0) {
                continue;
            }

            float confidence = sigmoid(Math.max(-88f, Math.min(88f, bestLogit)));
            if (confidence < threshold) {
                continue;
            }

            int boxOffset = q * 4;
            float cx = boxes.get(boxOffset);
            float cy = boxes.get(boxOffset + 1);
            float bw = boxes.get(boxOffset + 2);
            float bh = boxes.get(boxOffset + 3);

            float left = clamp((cx - bw * 0.5f) * frameWidth, 0f, frameWidth);
            float top = clamp((cy - bh * 0.5f) * frameHeight, 0f, frameHeight);
            float right = clamp((cx + bw * 0.5f) * frameWidth, 0f, frameWidth);
            float bottom = clamp((cy + bh * 0.5f) * frameHeight, 0f, frameHeight);

            if (right <= left || bottom <= top) {
                continue;
            }

            found.add(new Detection(left, top, right, bottom, bestClass,
                    labelFor(bestClass), confidence));
        }

        found.sort(Comparator.comparingDouble((Detection d) -> d.confidence).reversed());
        if (found.size() > maxDetections) {
            return new ArrayList<>(found.subList(0, maxDetections));
        }
        return found;
    }

    private int resolveBackgroundSlot(int numSlots) {
        if (configuredBackgroundClassId != null) {
            if (configuredBackgroundClassId == Integer.MIN_VALUE) {
                return -1;
            }
            int background = configuredBackgroundClassId;
            if (background < 0) {
                background += numSlots;
            }
            return (background >= 0 && background < numSlots) ? background : -1;
        }
        // Official COCO exports keep all 91 slots (class 90 is toothbrush, not background).
        if (numSlots == 91) {
            return -1;
        }
        return numSlots - 1;
    }

    private static float sigmoid(float x) {
        return (float) (1.0 / (1.0 + Math.exp(-x)));
    }

    private static float clamp(float value, float min, float max) {
        return Math.max(min, Math.min(max, value));
    }

    private String labelFor(int classId) {
        if (classId >= 0 && classId < labels.length) {
            return labels[classId];
        }
        return "class " + classId;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity,
                            Object userContext) {
        if (!draw || !(userContext instanceof List)) {
            return;
        }

        textPaint.setTextSize(Math.max(18f, Math.min(48f, 26f * scaleCanvasDensity)));
        boxPaint.setStrokeWidth(Math.max(2f, 4f * scaleCanvasDensity));

        for (Object item : (List<?>) userContext) {
            if (!(item instanceof Detection)) {
                continue;
            }
            Detection detection = (Detection) item;
            int color = CLASS_COLORS[detection.classId % CLASS_COLORS.length];
            boxPaint.setColor(color);
            textPaint.setColor(color);

            float left = detection.left * scaleBmpPxToCanvasPx;
            float top = detection.top * scaleBmpPxToCanvasPx;
            float right = detection.right * scaleBmpPxToCanvasPx;
            float bottom = detection.bottom * scaleBmpPxToCanvasPx;

            canvas.drawRect(left, top, right, bottom, boxPaint);
            canvas.drawText(detection.label + " "
                            + String.format(Locale.US, "%.2f", detection.confidence),
                    left, Math.max(textPaint.getTextSize(), top - 6f), textPaint);
        }
    }

    /** Latest detections, in the current camera frame's pixel coordinates. */
    public List<Detection> getDetections() {
        return detections;
    }

    /** Highest-confidence detection, or {@code null} if nothing passes the threshold. */
    public Detection getBestDetection() {
        List<Detection> current = detections;
        return current.isEmpty() ? null : current.get(0);
    }

    /** Highest-confidence detection of a particular class, or {@code null}. */
    public Detection getBestDetection(int classId) {
        for (Detection detection : detections) {
            if (detection.classId == classId) {
                return detection;
            }
        }
        return null;
    }

    /** Duration of the most recent inference (preprocess + model + decode). */
    public float getLastInferenceMs() {
        return lastInferenceMs;
    }

    /** Description of the most recent failure, or {@code null} if the last inference succeeded. */
    public String getLastError() {
        return lastError;
    }

    public int getInputSize() {
        return inputSize;
    }

    /** Names of the model's outputs, useful for debugging custom exports. */
    public Set<String> getOutputNames() {
        return session == null ? Collections.emptySet() : session.getOutputNames();
    }

    @Override
    public void close() {
        closed = true;

        synchronized (pendingLock) {
            if (pendingFrame != null) {
                pendingFrame.release();
                pendingFrame = null;
            }
            inferenceScheduled = false;
        }

        if (inferenceExecutor != null) {
            inferenceExecutor.shutdown();
            try {
                if (!inferenceExecutor.awaitTermination(2, TimeUnit.SECONDS)) {
                    inferenceExecutor.shutdownNow();
                }
            } catch (InterruptedException e) {
                inferenceExecutor.shutdownNow();
                Thread.currentThread().interrupt();
            }
            inferenceExecutor = null;
        }

        synchronized (sessionLock) {
            if (session != null) {
                try {
                    session.close();
                } catch (OrtException e) {
                    Log.w(TAG, "Error closing RF-DETR session", e);
                }
                session = null;
            }
        }
    }
}
