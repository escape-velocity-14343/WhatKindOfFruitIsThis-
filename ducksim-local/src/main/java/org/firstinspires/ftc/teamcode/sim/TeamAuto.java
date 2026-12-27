package org.firstinspires.ftc.teamcode.sim;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.concurrent.Semaphore;
import org.firstinspires.ftc.teamcode.subsystems.robot.Robot;

/** Lets the stock blocking OpMode run one iteration per simulator callback. */
public final class TeamAuto {
    private static final ThreadLocal<ducksim.Robot> ACTIVE_ROBOT = new ThreadLocal<>();
    private final ducksim.Robot robot;
    private final Semaphore nextTick = new Semaphore(0), yielded = new Semaphore(0);
    private final Thread opMode;
    private volatile boolean active = true, done;
    private volatile Throwable failure;

    public TeamAuto(ducksim.Robot robot, HardwareMap hardware, Robot auto) {
        this.robot = robot;
        opMode = Thread.ofVirtual().start(() -> {
            ACTIVE_ROBOT.set(robot);
            ElapsedTime.bindClock(() -> Math.round(robot.time() * 1_000_000_000));
            try {

                auto.bind(this, hardware);
                auto.runOpMode();
            } catch (InterruptedException ex) {
                if (active) failure = ex;
            } catch (Throwable ex) {
                failure = ex;
            } finally {
                try {
                    CommandScheduler.getInstance().reset();
                } finally {
                    ElapsedTime.clearClock();
                    ACTIVE_ROBOT.remove();
                    done = true;
                    yielded.release();
                }
            }
        });
        awaitYield();
    }

    public ducksim.Robot robot() { return robot; }
    public static void logTiming(String key, double value) {
        ducksim.Robot sim = ACTIVE_ROBOT.get();
        if (sim != null) sim.telemetry(key, value);
    }
    public boolean active() { return active; }
    public void awaitTick() throws InterruptedException {
        yielded.release();
        nextTick.acquire();
    }
    public void tick() {
        if (done) return;
        nextTick.release();
        awaitYield();
    }
    public void stop() {
        active = false;
        opMode.interrupt();
        try { opMode.join(1500); }
        catch (InterruptedException ex) { Thread.currentThread().interrupt(); }
    }
    private void awaitYield() {
        try { yielded.acquire(); }
        catch (InterruptedException ex) { Thread.currentThread().interrupt(); throw new IllegalStateException(ex); }
        if (failure != null) throw new IllegalStateException("TeamCode autonomous failed", failure);
    }
}
