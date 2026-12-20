package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.config.Config;

@Config
public class ShooterConstants {
    public static int autoOffset = -200;
    public static double[] pollenDistances = new double[]{
            40,
            48,
            56,
            62
    };

    public static double[] pollenFlywheelRpms = new double[]{
            2320,
            2376.36,
            2432.73,
            2475
    };

    public static double[] pollenTOFSeconds = new double[]{
            0.6521,
            0.85,
            1.05,
            1.25
    };

    public static double[] nectarDistances = new double[]{
            30,
            40,
            48,
            56,
            62
    };

    public static double[] nectarFlywheelRpms = new double[]{
            2483.64,
            2520,
            2549.09,
            2578.18,
            2600
    };

    public static double[] nectarTOFSeconds = new double[]{
            0.6,
            0.9,
            1.3,
            1.7,
            2.1
    };

    public static boolean enableSOTM = false;
    public static double offsetSeconds = 0.0875;
    public static double radiusOfPollenInches = 0.0;
    public static double smartTurretAimHighMult = 1;
    public static double smartTurretAimLowMult = -1;
}
