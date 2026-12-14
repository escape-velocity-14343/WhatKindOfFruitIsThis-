package org.firstinspires.ftc.teamcode.subsystems.vision.intake;

import android.graphics.Color;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.VisionPortal.ColorBlobLocatorProcessorMulti;
import org.firstinspires.ftc.teamcode.VisionPortal.ColorRange;
import org.firstinspires.ftc.teamcode.subsystems.vision.CameraBaseSubsystem;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor.Blob;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

@Config
public class IntakeCameraSubsystem extends CameraBaseSubsystem {
    // Dashboard-tunable HSV range for yellow DECODE pollen/artifacts.
    // Hue is in degrees (0-360 for both min and max); saturation/value are in
    // percent (0-100). Converted to OpenCV's 8-bit HSV (hue 0-179, sat/val 0-255)
    // by ColorRange.hsvRanges(). If a hue max is set below its min, the range wraps
    // through 360/0 (e.g. min 350, max 10 catches reds on both sides of the hue
    // circle) — wrap behavior is preserved by ColorRange.hsvRanges().
    // Defaults are STARTING values only (not field-verified): 40-75 deg covers
    // yellow while leaving room to avoid green/orange bleed; saturation/value
    // minimums (19.6/15.7%) are carried over from the prior intake ranges to
    // tolerate dimmer intake lighting. Verify/tune on-hub with IntakeVisionTest
    // (dashboard stream) under the real 670us exposure and intake lighting.
    public static double yellowMinHueDeg = 50;
    public static double yellowMaxHueDeg = 70;
    public static double yellowMinSaturationPct = 30;
    public static double yellowMaxSaturationPct = 255;
    public static double yellowMinValuePct = 70;
    public static double yellowMaxValuePct = 255;

    private final ColorBlobLocatorProcessorMulti intakeProcessor = new ColorBlobLocatorProcessorMulti(
            buildColorRanges().get(0),
            org.firstinspires.ftc.teamcode.VisionPortal.ImageRegion.asImageCoordinates(0, 0, 320, 240),
            ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY,
            Color.rgb(255, 120, 31),
            Color.rgb(255, 255, 255),
            Color.rgb(3, 227, 252)
    );

    private double[] lastAppliedTunables = null;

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

    public IntakeCameraSubsystem(HardwareMap hardwareMap, int viewId, Telemetry telemetry) {
        super(hardwareMap, viewId, telemetry, config);

        applyDashboardColorRanges();
        intakeProcessor.addFilter(new ColorBlobLocatorProcessor.BlobFilter(ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA, 500, 1000000));

        buildVisionPortal(intakeProcessor);
    }

    /** Snapshot of every dashboard tunable, for cheap change detection by callers (e.g. VisionTest). */
    public static double[] tunableValues() {
        return new double[]{
                yellowMinHueDeg, yellowMaxHueDeg,
                yellowMinSaturationPct, yellowMaxSaturationPct,
                yellowMinValuePct, yellowMaxValuePct
        };
    }

    /** Builds the OpenCV HSV range(s) for the current dashboard values (1 range, +1 if hue wraps through 360/0). */
    public static List<ColorRange> buildColorRanges() {
        return ColorRange.hsvRanges(
                yellowMinHueDeg, yellowMinSaturationPct, yellowMinValuePct,
                yellowMaxHueDeg, yellowMaxSaturationPct, yellowMaxValuePct);
    }

    public VisionPortal getVisionPortal() {
        return visionPortal;
    }

    public ColorBlobLocatorProcessorMulti getIntakeProcessor() {
        return intakeProcessor;
    }

    /**
     * Enables/disables the processor and updates the static config to match,
     * so {@code CameraBaseSubsystem.periodic()} doesn't immediately re-enable
     * it from {@code config.configs[0]} on the next loop.
     */
    public void setProcessorEnabled(boolean enabled) {
        config.configs[0].isProcessorEnabled = enabled;
        setProcessor(intakeProcessor, enabled);
    }

    /** Latest detected blobs, sorted by contour area descending (processor default sort). */
    public List<Blob> getBlobs() {
        return intakeProcessor.getBlobs();
    }

    private void applyDashboardColorRanges() {
        double[] current = tunableValues();
        if (Arrays.equals(current, lastAppliedTunables)) {
            return;
        }
        intakeProcessor.setColors(buildColorRanges());
        lastAppliedTunables = current;
    }

    @Override
    public void periodic() {
        super.periodic();
        applyDashboardColorRanges();
        logIntakeBlobs();
    }

    private void logIntakeBlobs() {
        List<Blob> blobs = intakeProcessor.getBlobs();
        telemetry.addData(getTelemetryPrefix() + "/BlobCount", blobs.size());
        if (blobs.isEmpty()) {
            telemetry.addData(getTelemetryPrefix() + "/LargestBlobArea", 0);
            telemetry.addData(getTelemetryPrefix() + "/LargestBlobCenterX", -1);
            telemetry.addData(getTelemetryPrefix() + "/LargestBlobCenterY", -1);
            telemetry.addData(getTelemetryPrefix() + "/LargestBlobRadius", 0);
        } else {
            // Blobs are sorted by contour area, descending, by the processor.
            Blob largest = blobs.get(0);
            telemetry.addData(getTelemetryPrefix() + "/LargestBlobArea", largest.getContourArea());
            telemetry.addData(getTelemetryPrefix() + "/LargestBlobCenterX", largest.getCircle().getX());
            telemetry.addData(getTelemetryPrefix() + "/LargestBlobCenterY", largest.getCircle().getY());
            telemetry.addData(getTelemetryPrefix() + "/LargestBlobRadius", largest.getCircle().getRadius());
        }
    }
}
