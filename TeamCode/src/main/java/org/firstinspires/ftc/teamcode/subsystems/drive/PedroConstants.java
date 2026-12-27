package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/** Starting values only: measure and tune on the robot before full-speed autonomous. */
@Config
public final class PedroConstants {
    private PedroConstants() {}
    // TODO: Replace Pedro's nominal defaults with this robot's measured values.
    public static double massKg = 10.65;
    public static double forwardVelocity = 81.34056;
    public static double lateralVelocity = 65.43028;
    public static double forwardZeroPowerAcceleration = -41.278;
    public static double lateralZeroPowerAcceleration = -59.7819;

    public static FollowerConstants follower() {
        return new FollowerConstants()
                .mass(massKg)
                .forwardZeroPowerAcceleration(forwardZeroPowerAcceleration)
                .lateralZeroPowerAcceleration(lateralZeroPowerAcceleration);
    }

    public static MecanumConstants drivetrain() {
        return new MecanumConstants()
                .leftFrontMotorName("driveFrontLeft")
                .leftRearMotorName("driveBackLeft")
                .rightFrontMotorName("driveFrontRight")
                .rightRearMotorName("driveBackRight")
                .leftFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
                .leftRearMotorDirection(DcMotorSimple.Direction.FORWARD)
                .rightFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
                .rightRearMotorDirection(DcMotorSimple.Direction.REVERSE)
                .xVelocity(forwardVelocity)
                .yVelocity(lateralVelocity);
    }
}
