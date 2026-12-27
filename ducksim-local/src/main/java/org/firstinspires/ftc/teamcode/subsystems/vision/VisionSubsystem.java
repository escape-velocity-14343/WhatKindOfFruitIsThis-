package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.arcrobotics.ftclib.command.SubsystemBase;
public final class VisionSubsystem extends SubsystemBase {
    public final HiveState aprilTag = new HiveState();
    public static final class HiveState {
        public boolean myHiveState = true;
        public boolean redHiveState = true;
    }
}
