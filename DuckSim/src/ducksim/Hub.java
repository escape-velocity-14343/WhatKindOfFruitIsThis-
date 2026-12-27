package ducksim;

import com.pedropathing.math.Pose;
import java.util.Arrays;
import java.util.Objects;
import java.util.ArrayDeque;

/** Simulated command and bulk-read timing for one REV hub. */
public final class Hub {
    public enum Cache { OFF, AUTO, MANUAL }
    public record Bulk(int frontLeft, int frontRight, int rearLeft, int rearRight,
                       Pose pose, double voltage, double sampledAt) {}

    private final World world;
    private final boolean expansion;
    private final double latency;
    private Cache mode = Cache.AUTO;
    private Bulk cached;
    private final boolean[] read = new boolean[6];
    private final double[] pending = new double[4];
    private record Write(double readyAt, double[] powers) {}
    private final ArrayDeque<Write> writes = new ArrayDeque<>();

    Hub(World world, boolean expansion, double latency) {
        this.world = world;
        this.expansion = expansion;
        this.latency = latency;
    }

    public Cache cacheMode() { return mode; }
    public void setCacheMode(Cache mode) {
        this.mode = Objects.requireNonNull(mode);
        clearBulkCache();
    }
    public void clearBulkCache() {
        cached = null;
        Arrays.fill(read, false);
    }
    public Bulk bulk() { return sample(0); }
    public int encoder(int port) {
        checkPort(port);
        var data = sample(port + 1);
        return switch (port) {
            case 0 -> data.frontLeft();
            case 1 -> data.frontRight();
            case 2 -> data.rearLeft();
            default -> data.rearRight();
        };
    }
    public Pose pose() { return sample(5).pose(); }
    public void setMotorPower(int port, double power) {
        checkPort(port);
        double value = World.clamp(power, -1, 1);
        if (pending[port] != value) {
            pending[port] = value;
            queueWrite();
        }
    }
    void drive(double[] powers) {
        if (!Arrays.equals(pending, powers)) {
            System.arraycopy(powers, 0, pending, 0, 4);
            queueWrite();
        }
    }
    private Bulk sample(int key) {
        if (mode == Cache.OFF || cached == null || (mode == Cache.AUTO && read[key])) {
            schedule();
            cached = world.sample(expansion);
            Arrays.fill(read, false);
        }
        read[key] = true;
        return cached;
    }
    private void schedule() {
        world.ioTime += latency;
    }
    private void queueWrite() {
        schedule();
        writes.addLast(new Write(world.elapsed + world.ioTime, pending.clone()));
    }
    void beginLoop() {
        if (mode == Cache.AUTO) clearBulkCache();
    }
    void advance() {
        while (!writes.isEmpty() && world.elapsed + 1e-9 >= writes.getFirst().readyAt()) {
            world.apply(expansion, writes.removeFirst().powers());
        }
    }
    void stop() {
        Arrays.fill(pending, 0);
        world.apply(expansion, pending);
        writes.clear();
    }
    private static void checkPort(int port) {
        if (port < 0 || port > 3) throw new IndexOutOfBoundsException("Hub motor ports are 0–3");
    }
}
