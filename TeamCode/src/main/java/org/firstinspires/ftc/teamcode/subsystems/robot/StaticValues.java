package org.firstinspires.ftc.teamcode.subsystems.robot;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.arcrobotics.ftclib.geometry.Translation2d;

/**
 * COORDINATE SYSTEM: FROM DRIVER POV, +X IS FORWARD, +Y IS LEFT
 */
@Config
public class StaticValues {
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

//-----------auto-----------
    //intake positions
    private static boolean[] usedIntake = {false, false, false};
    private static int intakeIndex = 0;
    private final static Pose2d rightShootingPosition = new Pose2d(-15, -64, Rotation2d.fromDegrees(90));
    private final static Pose2d leftShootingPosition = new Pose2d(-37, 56, Rotation2d.fromDegrees(-90));
    private static boolean isShootingRight = true;
    public static void useIntake(int i){
        usedIntake[i] = true;
        intakeIndex = i;
    }
    public static boolean isUsed(int i){
        return usedIntake[i];
    }

    //shooting position

    public static Pose2d getShootingPosition(){
        if(isShootingRight){
            return rightShootingPosition;
        } else{
            return leftShootingPosition;
        }
    }
    public static void shootRight(){
        isShootingRight = true;
    }
    public static void shootLeft(){
        isShootingRight = false;
    }

    //intake position
    public static int getIntakeIndex(){
        return intakeIndex;
    }

}
