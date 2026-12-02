package org.firstinspires.ftc.teamcode.subsystems.vision.intake;

import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.core.Size;

import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvPipeline;

import java.util.ArrayList;
import java.util.List;

public class SimpleColorPipeline extends OpenCvPipeline {
    private Mat hsvMat = new Mat();
    private Mat mask = new Mat();
    private Mat hierarchy = new Mat();
    private Mat kernel = Imgproc.getStructuringElement(Imgproc.MORPH_ELLIPSE, new Size(5, 5));

    // Store detected ball centers/radii safely for your OpMode to read
    private volatile Point largestBallCenter = new Point(0, 0);
    private volatile double largestBallRadius = 0;

    // Filtering thresholds (tune these for your camera and distance)
    private static final double MIN_AREA = 500.0;
    private static final double MIN_CIRCULARITY = 0.70; // 1.0 is a perfect circle

    private double f = 0.15; // focal length in inches of the camera
    private double r = 0.0; // distance between center of ball and center of image plane

    @Override
    public Mat processFrame(Mat input) {
        int frameWidth = input.cols();   // or input.width()
        int frameHeight = input.rows();  // or input.height()

        // Convert input frame from RGB to HSV color space
        Imgproc.cvtColor(input, hsvMat, Imgproc.COLOR_RGB2HSV);

        // Define lower and upper HSV thresholds (e.g., for Yellow)
        Scalar lowerHSV = new Scalar(15, 100, 100);
        Scalar upperHSV = new Scalar(30, 255, 255);

        // Threshold the image to isolate the targeted color
        Core.inRange(hsvMat, lowerHSV, upperHSV, mask);

        // 3. Clean up noise with morphological opening/closing
        Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_OPEN, kernel);
        Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_CLOSE, kernel);

        // 4. Find external contours
        List<MatOfPoint> contours = new ArrayList<>();
        Imgproc.findContours(mask, contours, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);

        double maxArea = 0;
        Point bestCenter = null;
        float[] bestRadius = new float[1];

        for (MatOfPoint contour : contours) {
            double area = Imgproc.contourArea(contour);

            // Filter out small noise
            if (area > MIN_AREA) {
                MatOfPoint2f contour2f = new MatOfPoint2f(contour.toArray());
                double perimeter = Imgproc.arcLength(contour2f, true);

                // Circularity formula: (4 * pi * Area) / (Perimeter^2)
                double circularity = (4 * Math.PI * area) / (perimeter * perimeter);

                if (circularity > MIN_CIRCULARITY) {
                    // Draw valid ball contours in green
                    Imgproc.drawContours(input, List.of(contour), -1, new Scalar(0, 255, 0), 2);

                    // Track the largest valid ball
                    if (area > maxArea) {
                        maxArea = area;
                        bestCenter = new Point();
                        Imgproc.minEnclosingCircle(contour2f, bestCenter, bestRadius);
                    }
                }
                contour2f.release();
            }
            contour.release();
        }

        // Update thread-safe variables and draw target circle
        if (bestCenter != null) {
            largestBallCenter = bestCenter;

            largestBallCenter.x -= frameWidth/2;
            largestBallCenter.y -= frameHeight/2;

            largestBallRadius = bestRadius[0];
            Imgproc.circle(input, bestCenter, (int) bestRadius[0], new Scalar(255, 0, 0), 3);

        } else {
            largestBallRadius = 0;
        }

        return input;
    }

    public Point getLargestBallCenter() {
        return largestBallCenter;
    }

    public double getLargestBallRadius() {
        return largestBallRadius;
    }
}