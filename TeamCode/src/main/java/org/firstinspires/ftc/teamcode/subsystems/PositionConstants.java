package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.arcrobotics.ftclib.geometry.Transform2d;
import com.arcrobotics.ftclib.geometry.Translation2d;

import java.util.Arrays;

import gay.zharel.fateweaver.schemas.CustomStructSchema;
import gay.zharel.fateweaver.schemas.DoubleSchema;

/**
 * COORDINATE SYSTEM: FROM DRIVER POV, +X IS FORWARD, +Y IS LEFT
 */
@Config
public class PositionConstants {
    public static double goalX = -12.742;  // -12.75
    public static double goalY = 16.05;

    public static double goalXOffset = 0;
    public static double goalYOffset = 0;

    //public static Pose2d LEFT_GOAL_POSE = new Pose2d(goalX, goalY, new Rotation2d());
    //public static Pose2d RIGHT_GOAL_POSE = new Pose2d(LEFT_GOAL_POSE.getX(), -LEFT_GOAL_POSE.getY(), LEFT_GOAL_POSE.getRotation());

    public static boolean rightGoalIsUp = true;

    public static boolean applyOffsets = false;

    public static Pose2d getGoalPose() {
        if (applyOffsets) return rightGoalIsUp ? new Pose2d(goalX - goalXOffset, -goalY - goalYOffset, new Rotation2d()) : new Pose2d(goalX - goalXOffset, goalY - goalYOffset, new Rotation2d());
        else return rightGoalIsUp ? new Pose2d(goalX , -goalY, new Rotation2d()) : new Pose2d(goalX, goalY, new Rotation2d());
    }

    /**
     * relative to robot
     */
    public static Translation2d TURRET_OFFSET = new Translation2d(0, 0);

}
