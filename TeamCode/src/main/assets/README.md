# Vision model assets

This folder holds the exported models used by the `Vision` test OpModes.

## TFLite (YOLO26 ball detector)

```
TeamCode/src/main/assets/balls_int8_160.tflite   (default, fast)
TeamCode/src/main/assets/balls_int8.tflite       (320px, higher recall)
```

Loaded by `subsystems/vision/tflite/TfliteBallProcessor` and exercised by
`TfliteBallVisionTest`. `.tflite` is kept uncompressed in the APK (see
`androidResources` in `TeamCode/build.gradle`) because the interpreter
memory-maps the asset. See `subsystems/vision/tflite/README.md` for the measured
speed/accuracy tradeoff between the two models.

## RF-DETR ONNX

Put the exported model here:

```
TeamCode/src/main/assets/rfdetr.onnx
```

Optionally add class names, one per line, starting at class id 0:

```
TeamCode/src/main/assets/labels.txt
```

If `labels.txt` is missing, detections are reported as `class <id>`.

## Exporting from RF-DETR

```python
from rfdetr import RFDETRSmall  # or RFDETRNano / RFDETRMedium / ...

model = RFDETRSmall()
model.export(format="onnx")
# writes output/inference_model.onnx
```

Rename that file to `rfdetr.onnx` (or change `MODEL_ASSET` in `RfDetrVisionTest`).
Use an FP32 export; the processor reads the input size from the model, so Nano (384) and
Small (512) exports both work without changes.

## Expected model interface

`RfDetrProcessor` matches RF-DETR's ONNX export contract:

- Input: `[1, 3, H, W]` float32 NCHW, RGB, ImageNet-normalized.
- Output `dets`: `[1, Q, 4]` normalized `cxcywh` boxes.
- Output `labels`: `[1, Q, numClasses + 1]` raw logits.

## Class-slot layout

Custom / Roboflow-trained checkpoints normally use the last logit slot as background, which is
the default. The official 91-slot COCO export keeps every slot, and the processor detects that
automatically. Override with `setBackgroundClassId(...)` if a custom export is unusual
(`Integer.MIN_VALUE` keeps every slot).

## Performance notes

- On first launch the model is streamed once into app-private storage
  (`filesDir/rfdetr-models/`) and then memory-mapped by ONNX Runtime. This avoids holding a
  100+ MB model in the Java heap, which would otherwise risk an OOM on the Control Hub.
- Preprocessing reuses Mats, a direct NCHW buffer, and normalization lookup tables, so there is
  no meaningful per-frame garbage.
- `setAsync(true)` moves inference to a background thread that always consumes the newest frame,
  keeping the camera portal responsive. Detections then lag by at most one inference.
- `setMinInferenceIntervalMs(...)` limits how often the model runs while still drawing the latest
  results on every frame.
- `setNumThreads(...)` overrides ONNX Runtime's intra-op thread count (`0` = automatic).
- `setUseNnapi(true)` tries the NNAPI provider and falls back to CPU if the session fails to
  build. For transformer models NNAPI is often slower than the CPU provider, so measure first.
