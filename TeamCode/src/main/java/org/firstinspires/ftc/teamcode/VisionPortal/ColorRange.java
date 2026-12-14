/*
 * Copyright (c) 2024 FIRST
 *
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to
 * endorse or promote products derived from this software without specific prior
 * written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR
 * TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode.VisionPortal;

import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.opencv.core.Scalar;

import java.util.ArrayList;
import java.util.List;

/**
 * An {@link ColorRange represents a 3-channel minimum/maximum
 * range for a given color space}
 */
public class ColorRange
{
    protected final ColorSpace colorSpace;
    protected final Scalar min;
    protected final Scalar max;

    // -----------------------------------------------------------------------------
    // DEFAULT OPTIONS
    // -----------------------------------------------------------------------------

    public static final ColorRange BLUE = new ColorRange(
            ColorSpace.YCrCb,
            new Scalar( 16,   0, 155),
            new Scalar(255, 127, 255)
    );

    public static final ColorRange RED = new ColorRange(
            ColorSpace.YCrCb,
            new Scalar( 32, 176,  0),
            new Scalar(255, 255, 132)
    );

    public static final ColorRange YELLOW = new ColorRange(
            ColorSpace.YCrCb,
            new Scalar( 32, 128,   0),
            new Scalar(255, 170, 120)
    );

    public static final ColorRange GREEN = new ColorRange(
            ColorSpace.YCrCb,
            new Scalar( 32,   0,   0),
            new Scalar(255, 120, 133)
    );

    public static final ColorRange ARTIFACT_GREEN = new ColorRange(
            ColorSpace.YCrCb,
            new Scalar( 32,  50, 118),
            new Scalar(255, 105, 145)
    );

    public static final ColorRange ARTIFACT_PURPLE = new ColorRange(
            ColorSpace.YCrCb,
            new Scalar( 32, 135, 135),
            new Scalar(255, 155, 169)
    );

    // -----------------------------------------------------------------------------
    // ROLL YOUR OWN
    // -----------------------------------------------------------------------------

    public ColorRange(ColorSpace colorSpace, Scalar min, Scalar max)
    {
        this.colorSpace = colorSpace;
        this.min = min;
        this.max = max;
    }

    public ColorSpace getColorSpace()
    {
        return colorSpace;
    }

    public Scalar getMin()
    {
        return min;
    }

    public Scalar getMax()
    {
        return max;
    }

    // -----------------------------------------------------------------------------
    // HSV IN HUMAN UNITS (DEGREES / PERCENT)
    // -----------------------------------------------------------------------------

    /**
     * Builds HSV range(s) from human-friendly units for dashboard tuning:
     * hue in degrees (0-360 for both min and max) and saturation/value in
     * percent (0-100). Internally converts to OpenCV's 8-bit HSV units
     * (hue 0-179, saturation/value 0-255) used by {@code Core.inRange}.
     *
     * <p>If {@code minHueDeg > maxHueDeg} the range wraps through 360/0
     * (e.g. red 350 -&gt; 10) and two ranges are returned; otherwise one.
     */
    public static List<ColorRange> hsvRanges(
            double minHueDeg, double minSaturationPct, double minValuePct,
            double maxHueDeg, double maxSaturationPct, double maxValuePct)
    {
        double minHue = normalizeHueDeg(minHueDeg);
        double maxHue = clamp(maxHueDeg, 0, 360);
        double minSat = percentToOpenCv(minSaturationPct);
        double maxSat = percentToOpenCv(maxSaturationPct);
        double minVal = percentToOpenCv(minValuePct);
        double maxVal = percentToOpenCv(maxValuePct);

        List<ColorRange> ranges = new ArrayList<>();
        if (maxHue >= 360 || minHue <= maxHue)
        {
            ranges.add(new ColorRange(
                    ColorSpace.HSV,
                    new Scalar(hueDegToOpenCvMin(minHue), minSat, minVal),
                    new Scalar(hueDegToOpenCvMax(maxHue), maxSat, maxVal)));
        }
        else
        {
            // Wrapped range, e.g. 350 -> 10 degrees: [350, 360] and [0, 10].
            ranges.add(new ColorRange(
                    ColorSpace.HSV,
                    new Scalar(hueDegToOpenCvMin(minHue), minSat, minVal),
                    new Scalar(179, maxSat, maxVal)));
            ranges.add(new ColorRange(
                    ColorSpace.HSV,
                    new Scalar(0, minSat, minVal),
                    new Scalar(hueDegToOpenCvMax(maxHue), maxSat, maxVal)));
        }
        return ranges;
    }

    private static double normalizeHueDeg(double hueDeg)
    {
        double normalized = hueDeg % 360;
        return normalized < 0 ? normalized + 360 : normalized;
    }

    private static double hueDegToOpenCvMin(double normalizedHueDeg)
    {
        return clamp(normalizedHueDeg / 2.0, 0, 179);
    }

    private static double hueDegToOpenCvMax(double hueDeg)
    {
        if (hueDeg >= 360)
        {
            return 179;
        }
        return clamp(normalizeHueDeg(hueDeg) / 2.0, 0, 179);
    }

    private static double percentToOpenCv(double pct)
    {
        return clamp(pct, 0, 100) / 100.0 * 255.0;
    }

    private static double clamp(double value, double min, double max)
    {
        return Math.max(min, Math.min(max, value));
    }
}
