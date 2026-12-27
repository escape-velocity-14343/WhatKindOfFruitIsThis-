package com.qualcomm.robotcore.hardware;

import java.util.Map;
import java.util.List;
import com.qualcomm.hardware.lynx.LynxModule;

public final class HardwareMap {
    public final Map<String, DcMotor> dcMotor;
    private final ducksim.Robot simulator;
    public HardwareMap(ducksim.Robot simulator, Map<String, DcMotor> motors) {
        this.simulator = simulator;
        dcMotor = Map.copyOf(motors);
    }
    public ducksim.Robot simulator() { return simulator; }
    public <T> List<T> getAll(Class<T> type) {
        if (type != LynxModule.class) return List.of();
        return List.of(type.cast(new LynxModule(simulator.controlHub)),
                type.cast(new LynxModule(simulator.expansionHub)));
    }
}
