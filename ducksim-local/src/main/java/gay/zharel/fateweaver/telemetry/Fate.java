package gay.zharel.fateweaver.telemetry;

import org.firstinspires.ftc.teamcode.sim.TeamAuto;

public final class Fate {
    private Fate() {}
    public static void log(String key, double value) { TeamAuto.logTiming(key, value); }
}
