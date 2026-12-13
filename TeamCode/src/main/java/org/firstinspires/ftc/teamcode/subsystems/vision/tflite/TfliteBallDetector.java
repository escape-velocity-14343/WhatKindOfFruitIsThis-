package org.firstinspires.ftc.teamcode.subsystems.vision.tflite;

import android.content.Context;
import android.content.res.AssetFileDescriptor;

import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.tensorflow.lite.DataType;
import org.tensorflow.lite.Interpreter;

import java.io.FileInputStream;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.nio.MappedByteBuffer;
import java.nio.channels.FileChannel;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * On-device YOLO/TFLite ball detector for the REV Control Hub.
 *
 * <p>Supports the exported layouts used by Ultralytics:
 * <ul>
 *   <li>standard YOLO: [1, 4+nc, N] or [1, N, 4+nc] (no objectness, v8+)</li>
 *   <li>YOLO26 end-to-end: [1, N, 6] = x1,y1,x2,y2,score,class</li>
 * </ul>
 *
 * <p>The input resolution is read from the model, so 160x160, 192x192, 256x256 and 320x320
 * exports all work without code changes. Input can be float32, int8 or uint8; quantization
 * parameters are read from the interpreter and folded into a 256-entry lookup table, so
 * preprocessing costs one array read per channel instead of a multiply per pixel.
 *
 * <p>Not thread-safe: call {@link #detect(Mat)} from one thread only.
 */
public final class TfliteBallDetector implements AutoCloseable {

    public static final float DEFAULT_CONFIDENCE = 0.35f;
    private static final float NMS_IOU = 0.45f;
    private static final int DEFAULT_THREADS = 4;

    public static final class Detection {
        public final float x1, y1, x2, y2, score;
        public final int classId;

        Detection(float x1, float y1, float x2, float y2, float score, int classId) {
            this.x1 = x1; this.y1 = y1; this.x2 = x2; this.y2 = y2;
            this.score = score; this.classId = classId;
        }

        public float cx() { return (x1 + x2) * 0.5f; }
        public float cy() { return (y1 + y2) * 0.5f; }
        public float radius() { return Math.max(x2 - x1, y2 - y1) * 0.5f; }

        @Override
        public String toString() {
            return String.format(Locale.US, "%.2f@(%.0f,%.0f)", score, cx(), cy());
        }
    }

    private final Interpreter interpreter;
    private final int numClasses;

    private final int inputW;
    private final int inputH;
    private final int pixels;

    private final boolean inputFloat;
    private final boolean inputSigned;

    private final float[] lutFloat = new float[256];
    private final byte[] lutByte = new byte[256];

    private final ByteBuffer inputBuffer;
    private final FloatBuffer inputFloatView;
    private final byte[] pixelBytes;
    private final float[] floatScratch;
    private final byte[] byteScratch;

    private final Mat resized = new Mat();
    private final Mat letterboxed = new Mat();
    private final Mat rgb = new Mat();

    private final boolean outputFloat;
    private final float outputScale;
    private final int outputZeroPoint;
    private final float[][][] output3;
    private final float[][] output2;
    private final byte[][][] qOutput3;
    private final byte[][] qOutput2;

    private float confidenceThreshold = DEFAULT_CONFIDENCE;

    // Cached letterbox geometry; recomputed only when the frame size changes.
    private int frameW = -1;
    private int frameH = -1;
    private float scale;
    private int padX;
    private int padY;

    private float lastPreprocessMs;
    private float lastInferenceMs;
    private float lastDecodeMs;

    public TfliteBallDetector(Context context, String assetName, int numClasses) throws IOException {
        this(context, assetName, numClasses, DEFAULT_THREADS);
    }

    public TfliteBallDetector(Context context, String assetName, int numClasses, int numThreads)
            throws IOException {
        this.numClasses = numClasses;

        MappedByteBuffer model = loadModel(context, assetName);
        Interpreter.Options options = new Interpreter.Options();
        options.setNumThreads(numThreads);
        // XNNPACK is the fast CPU path for the float convolutions in a dynamic-range
        // quantized model. It is the default in recent TFLite, but be explicit.
        options.setUseXNNPACK(true);
        interpreter = new Interpreter(model, options);

        int[] inShape = interpreter.getInputTensor(0).shape();
        if (inShape.length != 4 || inShape[3] != 3 || inShape[1] <= 0 || inShape[2] <= 0) {
            throw new IllegalArgumentException("Expected NHWC input [1,H,W,3], got "
                    + java.util.Arrays.toString(inShape));
        }
        inputH = inShape[1];
        inputW = inShape[2];
        pixels = inputW * inputH;

        DataType dtype = interpreter.getInputTensor(0).dataType();
        inputFloat = dtype == DataType.FLOAT32;
        inputSigned = dtype == DataType.INT8;
        if (!inputFloat && dtype != DataType.UINT8) {
            throw new IllegalArgumentException("Unsupported input dtype " + dtype);
        }

        for (int i = 0; i < 256; i++) {
            lutFloat[i] = i / 255f;
        }
        if (!inputFloat) {
            float inputScale = interpreter.getInputTensor(0).quantizationParams().getScale();
            int inputZeroPoint = interpreter.getInputTensor(0).quantizationParams().getZeroPoint();
            if (!(inputScale > 0f)) {
                throw new IllegalArgumentException(
                        "Model input is quantized but has no scale; re-export it");
            }
            int lo = inputSigned ? -128 : 0;
            int hi = inputSigned ? 127 : 255;
            for (int i = 0; i < 256; i++) {
                // Model inputs are trained on 0..1 RGB, so quantize the normalized value.
                int q = Math.round((i / 255f) / inputScale + inputZeroPoint);
                lutByte[i] = (byte) Math.max(lo, Math.min(hi, q));
            }
        }

        int bytesPerChannel = inputFloat ? 4 : 1;
        inputBuffer = ByteBuffer.allocateDirect(pixels * 3 * bytesPerChannel)
                .order(ByteOrder.nativeOrder());
        inputFloatView = inputBuffer.asFloatBuffer();
        pixelBytes = new byte[pixels * 3];
        floatScratch = inputFloat ? new float[pixels * 3] : null;
        byteScratch = inputFloat ? null : new byte[pixels * 3];

        outputFloat = interpreter.getOutputTensor(0).dataType() == DataType.FLOAT32;
        if (outputFloat) {
            outputScale = 0f;
            outputZeroPoint = 0;
        } else {
            outputScale = interpreter.getOutputTensor(0).quantizationParams().getScale();
            outputZeroPoint = interpreter.getOutputTensor(0).quantizationParams().getZeroPoint();
        }

        int[] outShape = interpreter.getOutputTensor(0).shape();
        if (outShape.length == 3) {
            qOutput3 = outputFloat ? null : new byte[outShape[0]][outShape[1]][outShape[2]];
            output3 = new float[outShape[0]][outShape[1]][outShape[2]];
            output2 = null;
            qOutput2 = null;
        } else if (outShape.length == 2) {
            qOutput2 = outputFloat ? null : new byte[outShape[0]][outShape[1]];
            output2 = new float[outShape[0]][outShape[1]];
            output3 = null;
            qOutput3 = null;
        } else {
            throw new IllegalArgumentException("Unsupported output shape "
                    + java.util.Arrays.toString(outShape));
        }
    }

    private static MappedByteBuffer loadModel(Context context, String assetName) throws IOException {
        try (AssetFileDescriptor afd = context.getAssets().openFd(assetName);
             FileInputStream fis = new FileInputStream(afd.getFileDescriptor())) {
            FileChannel channel = fis.getChannel();
            return channel.map(FileChannel.MapMode.READ_ONLY, afd.getStartOffset(), afd.getDeclaredLength());
        }
    }

    /** Model input width, useful for turning pixel offsets into angles. */
    public int getInputWidth() { return inputW; }

    /** Model input height. */
    public int getInputHeight() { return inputH; }

    public void setConfidenceThreshold(float threshold) {
        confidenceThreshold = threshold;
    }

    public float getConfidenceThreshold() { return confidenceThreshold; }

    public float getLastPreprocessMs() { return lastPreprocessMs; }

    public float getLastInferenceMs() { return lastInferenceMs; }

    public float getLastDecodeMs() { return lastDecodeMs; }

    /**
     * Runs detection on an RGBA (or RGB / grayscale) camera frame and returns boxes in
     * frame pixels, ordered top to bottom.
     */
    public List<Detection> detect(Mat frame) {
        long t0 = System.nanoTime();
        letterbox(frame);
        fillInput();
        long t1 = System.nanoTime();

        if (output3 != null) {
            if (outputFloat) {
                interpreter.run(inputBuffer, output3);
            } else {
                interpreter.run(inputBuffer, qOutput3);
                dequantize3(qOutput3, output3);
            }
        } else {
            if (outputFloat) {
                interpreter.run(inputBuffer, output2);
            } else {
                interpreter.run(inputBuffer, qOutput2);
                dequantize2(qOutput2, output2);
            }
        }
        long t2 = System.nanoTime();

        List<Detection> raw = output3 != null ? decode3(output3) : decode2(output2);
        List<Detection> mapped = mapToFrame(raw);
        List<Detection> kept = nms(mapped);
        long t3 = System.nanoTime();

        lastPreprocessMs = (t1 - t0) / 1_000_000f;
        lastInferenceMs = (t2 - t1) / 1_000_000f;
        lastDecodeMs = (t3 - t2) / 1_000_000f;
        return kept;
    }

    private void letterbox(Mat frame) {
        int w = frame.width();
        int h = frame.height();
        if (w != frameW || h != frameH) {
            frameW = w;
            frameH = h;
            scale = Math.min((float) inputW / w, (float) inputH / h);
            int newW = Math.round(w * scale);
            int newH = Math.round(h * scale);
            padX = (inputW - newW) / 2;
            padY = (inputH - newH) / 2;
        }

        int newW = Math.round(w * scale);
        int newH = Math.round(h * scale);
        Imgproc.resize(frame, resized, new Size(newW, newH));
        // FTC's repackaged OpenCV has copyMakeBorder on Core, not Imgproc.
        Core.copyMakeBorder(resized, letterboxed, padY, inputH - newH - padY,
                padX, inputW - newW - padX, Core.BORDER_CONSTANT,
                new org.opencv.core.Scalar(114, 114, 114, 255));

        int channels = letterboxed.channels();
        Mat rgbFrame;
        if (channels == 4) {
            Imgproc.cvtColor(letterboxed, rgb, Imgproc.COLOR_RGBA2RGB);
            rgbFrame = rgb;
        } else if (channels == 3) {
            rgbFrame = letterboxed;
        } else if (channels == 1) {
            Imgproc.cvtColor(letterboxed, rgb, Imgproc.COLOR_GRAY2RGB);
            rgbFrame = rgb;
        } else {
            throw new IllegalStateException("Unsupported frame channel count: " + channels);
        }
        rgbFrame.get(0, 0, pixelBytes);
    }

    /**
     * Converts the RGB byte plane into the input tensor. Both paths are a single array read
     * per channel plus one bulk copy, which keeps the camera thread free.
     */
    private void fillInput() {
        if (inputFloat) {
            final float[] dst = floatScratch;
            final float[] lut = lutFloat;
            for (int i = 0, n = dst.length; i < n; i++) {
                dst[i] = lut[pixelBytes[i] & 0xFF];
            }
            inputFloatView.rewind();
            inputFloatView.put(dst);
            inputFloatView.rewind();   // run() reads from the current position
        } else {
            final byte[] dst = byteScratch;
            final byte[] lut = lutByte;
            for (int i = 0, n = dst.length; i < n; i++) {
                dst[i] = lut[pixelBytes[i] & 0xFF];
            }
            inputBuffer.rewind();
            inputBuffer.put(dst);
            inputBuffer.rewind();
        }
    }

    private List<Detection> mapToFrame(List<Detection> raw) {
        int w = frameW;
        int h = frameH;
        List<Detection> mapped = new ArrayList<>(raw.size());
        for (Detection d : raw) {
            float x1 = clamp((d.x1 - padX) / scale, 0, w - 1);
            float y1 = clamp((d.y1 - padY) / scale, 0, h - 1);
            float x2 = clamp((d.x2 - padX) / scale, 0, w - 1);
            float y2 = clamp((d.y2 - padY) / scale, 0, h - 1);
            mapped.add(new Detection(x1, y1, x2, y2, d.score, d.classId));
        }
        return mapped;
    }

    private void dequantize3(byte[][][] src, float[][][] dst) {
        boolean signed = interpreter.getOutputTensor(0).dataType() == DataType.INT8;
        for (int i = 0; i < src.length; i++)
            for (int j = 0; j < src[i].length; j++)
                for (int k = 0; k < src[i][j].length; k++) {
                    int q = signed ? src[i][j][k] : (src[i][j][k] & 0xFF);
                    dst[i][j][k] = (q - outputZeroPoint) * outputScale;
                }
    }

    private void dequantize2(byte[][] src, float[][] dst) {
        boolean signed = interpreter.getOutputTensor(0).dataType() == DataType.INT8;
        for (int i = 0; i < src.length; i++)
            for (int j = 0; j < src[i].length; j++) {
                int q = signed ? src[i][j] : (src[i][j] & 0xFF);
                dst[i][j] = (q - outputZeroPoint) * outputScale;
            }
    }

    // ---------------------------------------------------------------
    // Output decoding
    // ---------------------------------------------------------------
    private List<Detection> decode3(float[][][] out) {
        List<Detection> dets = new ArrayList<>();
        int d1 = out[0].length;      // dim 1
        int d2 = out[0][0].length;   // dim 2
        int expected = 4 + numClasses;

        if (d1 == expected) {                // [1, 4+nc, N]
            for (int i = 0; i < d2; i++) {
                int cls = bestClass(out[0], i, true);
                float score = out[0][4 + cls][i];
                if (score >= confidenceThreshold) addYolo(out[0], i, true, cls, score, dets);
            }
        } else if (d2 == expected) {         // [1, N, 4+nc]
            for (int i = 0; i < d1; i++) {
                int cls = bestClass(out[0], i, false);
                float score = out[0][i][4 + cls];
                if (score >= confidenceThreshold) addYolo(out[0], i, false, cls, score, dets);
            }
        } else if (d2 == 6) {                // [1, N, 6] end-to-end
            for (int i = 0; i < d1; i++) addEnd2End(out[0][i], dets);
        }
        return dets;
    }

    private List<Detection> decode2(float[][] out) {
        List<Detection> dets = new ArrayList<>();
        int d1 = out.length, d2 = out[0].length;
        int expected = 4 + numClasses;
        if (d1 == expected) {
            for (int i = 0; i < d2; i++) {
                int cls = bestClass(out, i, true);
                float score = out[4 + cls][i];
                if (score >= confidenceThreshold) addYolo(out, i, true, cls, score, dets);
            }
        } else if (d2 == expected) {
            for (int i = 0; i < d1; i++) {
                int cls = bestClass(out, i, false);
                float score = out[i][4 + cls];
                if (score >= confidenceThreshold) addYolo(out, i, false, cls, score, dets);
            }
        }
        return dets;
    }

    private int bestClass(float[][] m, int i, boolean cols) {
        int best = 0;
        float bestScore = -1;
        for (int c = 0; c < numClasses; c++) {
            float s = cols ? m[4 + c][i] : m[i][4 + c];
            if (s > bestScore) { bestScore = s; best = c; }
        }
        return best;
    }

    private void addYolo(float[][] m, int i, boolean cols, int cls, float score,
                         List<Detection> out) {
        float cx = cols ? m[0][i] : m[i][0];
        float cy = cols ? m[1][i] : m[i][1];
        float bw = cols ? m[2][i] : m[i][2];
        float bh = cols ? m[3][i] : m[i][3];
        detsAdd(cx, cy, bw, bh, score, cls, out);
    }

    private void detsAdd(float cx, float cy, float bw, float bh, float score, int cls,
                         List<Detection> out) {
        // Ultralytics TFLite exports emit boxes in input pixels; some exporters emit
        // normalized values instead, so rescale those.
        if (Math.max(Math.max(Math.abs(cx), Math.abs(cy)), Math.max(bw, bh)) <= 2.0f) {
            cx *= inputW; cy *= inputH; bw *= inputW; bh *= inputH;
        }
        out.add(new Detection(cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2, score, cls));
    }

    private void addEnd2End(float[] row, List<Detection> out) {
        float x1 = row[0], y1 = row[1], x2 = row[2], y2 = row[3], score = row[4];
        if (score < confidenceThreshold) return;
        int cls = Math.round(row[5]);
        if (Math.max(Math.max(x1, y1), Math.max(x2, y2)) <= 2.0f) {
            x1 *= inputW; y1 *= inputH; x2 *= inputW; y2 *= inputH;
        }
        out.add(new Detection(Math.min(x1, x2), Math.min(y1, y2),
                Math.max(x1, x2), Math.max(y1, y2), score, cls));
    }

    private static List<Detection> nms(List<Detection> dets) {
        dets.sort(Comparator.comparingDouble((Detection d) -> d.score).reversed());
        List<Detection> kept = new ArrayList<>();
        for (Detection d : dets) {
            boolean keep = true;
            for (Detection k : kept) {
                if (iou(d, k) > NMS_IOU) { keep = false; break; }
            }
            if (keep) kept.add(d);
        }
        Collections.sort(kept, (a, b) -> Float.compare(a.cy(), b.cy()));
        return kept;
    }

    private static float iou(Detection a, Detection b) {
        float x1 = Math.max(a.x1, b.x1), y1 = Math.max(a.y1, b.y1);
        float x2 = Math.min(a.x2, b.x2), y2 = Math.min(a.y2, b.y2);
        float inter = Math.max(0, x2 - x1) * Math.max(0, y2 - y1);
        float areaA = Math.max(0, a.x2 - a.x1) * Math.max(0, a.y2 - a.y1);
        float areaB = Math.max(0, b.x2 - b.x1) * Math.max(0, b.y2 - b.y1);
        float union = areaA + areaB - inter;
        return union > 0 ? inter / union : 0;
    }

    private static float clamp(float v, float lo, float hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    @Override
    public void close() {
        interpreter.close();
        resized.release();
        letterboxed.release();
        rgb.release();
    }
}
