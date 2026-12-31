package org.firstinspires.ftc.teamcode.subsystems.vision;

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

//import BallDetection;

public class SimpleBlobPipeline extends OpenCvPipeline {
    private Mat hsvMat = new Mat();
    private Mat mask = new Mat();
    private Mat mask2 = new Mat(); // for red color detection (two ranges)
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

    private ArrayList<BallDetection> detectedBalls = new ArrayList<>();

    // HSV thresholds (tune for your lighting)
    private static final Scalar YELLOW_LOWER = new Scalar(15, 100, 100);
    private static final Scalar YELLOW_UPPER = new Scalar(30, 255, 255);

    private static final Scalar BLUE_LOWER = new Scalar(100, 10, 10);
    private static final Scalar BLUE_UPPER = new Scalar(130, 255, 255);

    private static final Scalar RED_LOWER_1 = new Scalar(0, 100, 100);
    private static final Scalar RED_UPPER_1 = new Scalar(10, 255, 255);

    private static final Scalar RED_LOWER_2 = new Scalar(170, 100, 100);
    private static final Scalar RED_UPPER_2 = new Scalar(179, 255, 255);

    @Override
    public Mat processFrame(Mat input) {
        // Convert input frame from RGB to HSV color space
        Imgproc.cvtColor(input, hsvMat, Imgproc.COLOR_RGB2HSV);

        detectedBalls.clear(); // Clear previous detections

        // Detect Yellow
        Core.inRange(hsvMat, YELLOW_LOWER, YELLOW_UPPER, mask);
        processMask(input, mask, "YELLOW", new Scalar(255, 255, 0));

        // Detect Blue
        Core.inRange(hsvMat, BLUE_LOWER, BLUE_UPPER, mask);
        processMask(input, mask, "BLUE", new Scalar(0, 0, 255));

        // Detect Red (combine both ends of the Hue spectrum)
        Core.inRange(hsvMat, RED_LOWER_1, RED_UPPER_1, mask);
        Core.inRange(hsvMat, RED_LOWER_2, RED_UPPER_2, mask2);
        Core.bitwise_or(mask, mask2, mask);
        processMask(input, mask, "RED", new Scalar(255, 0, 0));

        return input;

        /*
        // Convert the 1-channel mask (black & white) to a 3-channel RGB frame for streaming
        Imgproc.cvtColor(mask, displayMat, Imgproc.COLOR_GRAY2RGB);

        // Return displayMat instead of input
        return displayMat;
        */
    }

    private void processMask(Mat input, Mat colorMask, String colorName, Scalar drawColor) {
        // Clean up noise with morphological opening/closing
        Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_OPEN, kernel);
        Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_CLOSE, kernel);

        // Get contours
        List<MatOfPoint> contours = new ArrayList<>();
        Imgproc.findContours(mask, contours, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);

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

                    // Calculate the center and radius of the detected ball and add to arraylist
                    Point center = new Point();
                    float[] radiusArray = new float[1];
                    Imgproc.minEnclosingCircle(contour2f, center, radiusArray);
                    double radius = radiusArray[0];

                    detectedBalls.add(new BallDetection(center, radius, colorName));

                    Imgproc.circle(input, center, (int) radius, drawColor, 3);
                }
                contour2f.release();
            }
            contour.release();
        }
    }

    /*
    f = Math.pow(largestBallCenter.x, 2) + (Math.pow(largestBallCenter.y, 2))
    */

    public Point getLargestBallCenter() {
        return largestBallCenter;
    }

    public double getLargestBallRadius() {
        return largestBallRadius;
    }

    public ArrayList<BallDetection> getDetectedBalls() {
        return new ArrayList<>(detectedBalls);
    }
}