package org.firstinspires.ftc.teamcode.shared;

/** Shared driver logic. This class builds on Android and on the desktop JVM. */
public final class DriveLogic {
    private DriveLogic() {}

    /** Returns normalized front-left, front-right, rear-left and rear-right powers. */
    public static double[] mecanum(double forward, double left, double turn) {
        double[] powers = {forward - left - turn, forward + left + turn,
                forward + left - turn, forward - left + turn};
        double scale = 1;
        for (double power : powers) scale = Math.max(scale, Math.abs(power));
        for (int i = 0; i < powers.length; i++) powers[i] /= scale;
        return powers;
    }
}
