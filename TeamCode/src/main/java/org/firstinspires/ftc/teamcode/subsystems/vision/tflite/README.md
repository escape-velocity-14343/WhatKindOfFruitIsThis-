# TFLite (YOLO26) ball detector

On-device detection: YOLO26n exported to INT8 TFLite, loaded with TensorFlow Lite in the
FTC SDK and wrapped as a `VisionProcessor`.

```
TeamCode/src/main/assets/balls_int8_160.tflite                 <- default (fast)
TeamCode/src/main/assets/balls_int8.tflite                     <- 320px (accuracy)
TeamCode/src/main/java/.../vision/tflite/TfliteBallDetector.java
TeamCode/src/main/java/.../vision/tflite/TfliteBallProcessor.java
TeamCode/src/main/java/.../TfliteBallVisionTest.java
```

## What actually limits speed on a Control Hub

The Control Hub is a Snapdragon 410: 4x Cortex-A53 @ 1.2 GHz, **no NPU**, Adreno 306.
Measured throughput for the 320px model is ~500 ms/frame, i.e. **~2.8 GFLOPS** — already
about a third of the chip's theoretical NEON peak. There is no slack left in the runtime to
recover by tuning.

Consequence: **neural-net detection at camera rate (30 FPS) is not physically possible on
this CPU.** 30 FPS needs <=33 ms/frame, roughly 0.1 GFLOPs of total work, which no YOLO
variant provides. Any claim otherwise is measurement error (see the trap below).

Cost scales with pixel count, so resolution is the only meaningful lever:

| Model | Input | PC (4 threads) | Expected Hub | Dataset P/R | Video P/R |
|---|---|---|---|---|---|
| `balls_int8.tflite` | 320 | 23.6 ms | ~2-3 FPS | 0.93 / 0.98 | 0.94 / 0.98 |
| `balls_int8_160.tflite` | 160 | 12.2 ms | ~5-7 FPS | 1.00 / 0.89 | 0.98 / 0.90 |

Dataset = 13 held-out labeled frames; video = 10 manually annotated frames of
`20261128_190229.mp4`. Both evaluated with the same preprocessing and decode as the Java
code, confidence 0.35.

Swapping models is one line: `TfliteBallProcessor.ASSET`, or `TfliteBallVisionTest.ASSET`.

## Getting more than ~7 FPS

1. **Classical vision for the control loop.** Colour/blob tracking runs at 30-60 FPS on this
   hardware; `subsystems/lib/VisionPortal/ColorBlobLocatorProcessorMulti` is already in this
   repo. Use the NN to confirm class/identity at 5-10 Hz and the blob pipeline to drive the
   turret.
2. **Full static INT8** would roughly double throughput again, but it cannot be produced on
   this machine: Windows Application Control blocks TF's
   `_pywrap_tensorflow_lite_calibration_wrapper`, which every calibrating quantizer needs.
   Build it on Linux/macOS (or `onnx2tf` on an unblocked machine) and drop it in; the Java
   side already supports int8/uint8 inputs and int8 outputs.
3. **A coprocessor** (Limelight 3A, Orange Pi 5, or similar running PhotonVision) is what
   actually delivers 30-60 FPS YOLO. The Hub's CPU will never do it.

## Sync vs async: why the boxes can lag the preview

`TfliteBallProcessor` is **synchronous by default**: every frame is detected on the camera
thread, so the overlay always belongs to the frame you are looking at. The cost is that the
whole camera pipeline runs at the detection rate — at ~150 ms per inference the preview is
~6 FPS.

`setAsync(true)` moves inference to a worker thread. The preview then runs at full camera
FPS, but detections necessarily come from a frame that is up to one inference old, so boxes
trail moving objects. That lag is not a bug and cannot be removed: the preview is live while
the numbers were computed from an earlier frame.

Use `getLastDetectionAgeMs()` to know exactly how stale the current boxes are. In sync mode
it equals the detect cost; in async mode it includes the wait behind a running inference.
`TfliteBallVisionTest` shows it on telemetry and lets you toggle modes with **B**.

Async mode also:

- queues to a depth of one and drops the rest, so latency stays at one inference;
- keeps your OpMode loop from blocking on inference;
- allocates nothing per frame (two-Mat pool, reused buffers).

If you need both a smooth preview *and* boxes on the right pixels, the only way is a faster
inference — see the speed section above.

## Preprocessing

Per frame: letterbox to the model's own input size (read from the tensor, not hardcoded),
convert to RGB, then one 256-entry lookup per channel instead of a divide per pixel, then a
single bulk copy into a direct `ByteBuffer`. Float32, int8 and uint8 inputs all work;
quantization parameters are read from the interpreter.

`detect()` reports `getLastPreprocessMs()`, `getLastInferenceMs()` and `getLastDecodeMs()`;
the processor adds `getLastCycleMs()` and `getInferenceFps()`. If you change something,
read those numbers instead of guessing.

## Export notes (important)

Export with the **`tf_converter`** backend:

```powershell
python -m onnx2tf -i best_160.onnx -o out160 -tb tf_converter -odrqt
```

The newer `flatbuffer_direct` backend (2.6.9's alternative) produced models that are
**~15x slower** (496 ops with 118 int32 shape tensors vs 429 ops) because they fall off
XNNPACK and run on reference kernels. It also silently produced a 192px model that loads but
outputs max confidence 0.03 — always validate a new export on labeled frames before
trusting it.

## Model contract

`TfliteBallDetector` accepts the usual Ultralytics layouts:

| Output | Meaning |
|---|---|
| `[1, 4+nc, N]` | standard YOLO v8+ (no objectness) |
| `[1, N, 4+nc]` | transposed standard YOLO |
| `[1, N, 6]` | YOLO26 end-to-end: `x1,y1,x2,y2,score,class` |

Input must be NHWC `[1,H,W,3]`; any square size works. Boxes are emitted in input pixels by
Ultralytics exports, and normalized values are detected and rescaled automatically.

## Using it

```java
TfliteBallProcessor processor = new TfliteBallProcessor(hardwareMap.appContext);
VisionPortal portal = new VisionPortal.Builder()
        .setCamera(hardwareMap.get(WebcamName.class, "intakeCam"))
        .setCameraResolution(new Size(640, 480))
        .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
        .addProcessor(processor)
        .build();

processor.setConfidenceThreshold(0.35f);   // trade precision for recall
List<TfliteBallDetector.Detection> balls = processor.getDetections();
TfliteBallDetector.Detection best = processor.getBest();
```

`TfliteBallVisionTest` reports camera FPS, detection FPS, inference time and cycle time, so
you can see exactly where the millisecond budget goes on the robot.
