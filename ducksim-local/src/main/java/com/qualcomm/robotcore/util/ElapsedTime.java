package com.qualcomm.robotcore.util;

import java.util.concurrent.TimeUnit;
import java.util.function.LongSupplier;

public final class ElapsedTime {
    private static final ThreadLocal<LongSupplier> CLOCK = new ThreadLocal<>();
    private long started;
    public static void bindClock(LongSupplier clock) { CLOCK.set(clock); }
    public static void clearClock() { CLOCK.remove(); }
    private static long now() {
        LongSupplier clock = CLOCK.get();
        return clock == null ? System.nanoTime() : clock.getAsLong();
    }
    public ElapsedTime() { reset(); }
    public ElapsedTime(long ignoredWallClockStart) { reset(); }
    public void reset() { started = now(); }
    public long nanoseconds() { return now() - started; }
    public long time(TimeUnit unit) { return unit.convert(nanoseconds(), TimeUnit.NANOSECONDS); }
    public double seconds() { return nanoseconds() / 1e9; }
    public double milliseconds() { return nanoseconds() / 1e6; }
}
