package org.firstinspires.ftc.teamcode.subsystems.vision;

import org.opencv.core.Point;

public class BallDetection {
    private Point center;
    private double radius;

    private String color; // "RED", "BLUE", "YELLOW"

    public BallDetection(Point center, double radius, String color) {
        this.center = center;
        this.radius = radius;
        this.color = color;
    }

    public Point getCenter() {
        return center;
    }
    public double getRadius() {
        return radius;
    }
    public String getColor() {
        return color;
    }
}