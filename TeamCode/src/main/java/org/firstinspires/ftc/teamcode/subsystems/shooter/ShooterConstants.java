package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.config.Config;

@Config
public class ShooterConstants {
    public static int autoOffset = 0;
    public static double[] pollenDistances = new double[]{
            35,
            48,
            51,
            68,
            75
    };

    public static double[] pollenFlywheelRpms = new double[]{
            2900,
            2925,
            3000,
            3175,
            3250
    };

    public static double[] pollenTOFSeconds = new double[]{
            0.455,
            0.565,
            0.64,
            0.885,
            0.95
    };

    public static double[] nectarDistances = new double[]{
            30,
            40,
            48,
            56,
            62
    };

    public static double[] nectarFlywheelRpms = new double[]{
            2950,
            3000,
            3070,
            3253,
            3300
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
