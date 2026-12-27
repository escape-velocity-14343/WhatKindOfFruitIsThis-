package ducksim;

import com.pedropathing.math.Pose;
import java.io.*;
import java.util.*;

record Frame(Phase phase, double elapsed, double remaining, Pose pose, double speed, int side,
             int red, int blue, int inventory, int impacts, double loopMs, double ioMs,
             double callbackMs, double voltage, double flowerLift, double turretYaw, boolean intakeRunning,
             ChassisProfile chassis, double rampProgress,
             int[] encoders, int[][] flowerPieces,
             int[] flowerOwner, int[] tips, double[] lastTipAt, int[][] cellPieces, int[] nectar, List<World.Piece> pieces,
             List<Pose> trail, List<Pose> route, Map<String, String> telemetry) {
    static Frame from(World w) {
        double duration = switch (w.phase) {
            case AUTO -> 30; case TRANSITION -> 8; case TELEOP -> 120; default -> 0;
        };
        var hub = w.sample(false);
        return new Frame(w.phase, w.elapsed, Math.max(0, duration - w.elapsed + w.phaseStarted),
                w.pose, w.velocity.linSpeed(), w.side, w.score(0), w.score(1), w.inventory.size(),
                w.impacts, w.loopSeconds * 1000, w.ioTime * 1000, w.callbackMs, hub.voltage(), w.flowerLift, w.turretYaw,
                w.auxiliary[0] > .5 && w.phase != Phase.FINISHED,
                w.chassis, w.rampProgress,
                new int[]{hub.frontLeft(), hub.frontRight(), hub.rearLeft(), hub.rearRight()},
                w.flowers.stream().map(Frame::kinds).toArray(int[][]::new),
                w.flowers.stream().mapToInt(f -> f.stream().filter(k -> k >= 0).reduce((a, b) -> b).orElse(-1)).toArray(),
                w.tips.clone(), w.lastTipAt.clone(),
                new int[][]{kinds(w.cells.get(w.tips[0] % 2)), kinds(w.cells.get(2 + w.tips[1] % 2))},
                new int[]{5 - w.released[0], 5 - w.released[1]},
                w.visiblePieces(),
                List.copyOf(w.trail), w.route, new LinkedHashMap<>(w.telemetry));
    }
    private static int[] kinds(Deque<Integer> pieces) {
        return pieces.stream().mapToInt(Integer::intValue).toArray();
    }

    void write(DataOutputStream out) throws IOException {
        out.writeInt(phase.ordinal());
        out.writeDouble(elapsed);
        out.writeDouble(remaining);
        writePose(out, pose);
        out.writeDouble(speed);
        for (int n : new int[]{side, red, blue, inventory, impacts}) out.writeInt(n);
        for (double n : new double[]{loopMs, ioMs, callbackMs, voltage, flowerLift, turretYaw}) out.writeDouble(n);
        out.writeBoolean(intakeRunning);
        for (double n : new double[]{chassis.length(), chassis.width(), chassis.loweredReach(),
                chassis.rampWidth(), rampProgress}) out.writeDouble(n);
        for (int[] list : new int[][]{encoders, flowerOwner, tips, nectar}) {
            for (int n : list) out.writeInt(n);
        }
        for (int[][] stacks : new int[][][]{flowerPieces, cellPieces}) {
            for (int[] stack : stacks) {
                out.writeInt(stack.length);
                for (int kind : stack) out.writeInt(kind);
            }
        }
        for (double n : lastTipAt) out.writeDouble(n);
        out.writeInt(pieces.size());
        for (var p : pieces) {
            out.writeInt(p.kind()); out.writeDouble(p.x()); out.writeDouble(p.y()); out.writeDouble(p.z());
        }
        writePoses(out, trail);
        writePoses(out, route);
        out.writeInt(telemetry.size());
        for (var entry : telemetry.entrySet()) {
            out.writeUTF(entry.getKey()); out.writeUTF(entry.getValue());
        }
        out.flush();
    }
    static Frame read(DataInputStream in) throws IOException {
        var phase = Phase.values()[count(in, 3)];
        double elapsed = in.readDouble(), remaining = in.readDouble();
        Pose p = readPose(in);
        double speed = in.readDouble();
        int side = in.readInt(), red = in.readInt(), blue = in.readInt();
        int inventory = in.readInt(), impacts = in.readInt();
        double loop = in.readDouble(), io = in.readDouble(), callback = in.readDouble(), voltage = in.readDouble();
        double flowerLift = in.readDouble();
        double turretYaw = in.readDouble();
        boolean intakeRunning = in.readBoolean();
        var chassis = new ChassisProfile(in.readDouble(), in.readDouble(), in.readDouble(), in.readDouble());
        double rampProgress = in.readDouble();
        int[] enc = ints(in, 4), owners = ints(in, 4);
        int[] tips = ints(in, 2), nectar = ints(in, 2);
        int[][] flowers = stacks(in, 4), cells = stacks(in, 2);
        double[] lastTipAt = {in.readDouble(), in.readDouble()};
        var pieces = new ArrayList<World.Piece>();
        for (int n = count(in, 100); n > 0; n--) {
            pieces.add(new World.Piece(in.readInt(), in.readDouble(), in.readDouble(), in.readDouble()));
        }
        var trail = readPoses(in);
        var route = readPoses(in);
        var data = new LinkedHashMap<String, String>();
        for (int n = count(in, 12); n > 0; n--) data.put(in.readUTF(), in.readUTF());
        return new Frame(phase, elapsed, remaining, p, speed, side, red, blue, inventory, impacts,
                loop, io, callback, voltage, flowerLift, turretYaw, intakeRunning, chassis, rampProgress,
                enc, flowers, owners, tips, lastTipAt, cells, nectar,
                pieces, trail, route, data);
    }
    double cellRaised(int index) {
        int side = index / 2;
        boolean up = index % 2 == tips[side] % 2;
        return HiveCell.raisedFraction(up, tips[side] == 0 ? World.HIVE_TIP_SECONDS : elapsed - lastTipAt[side]);
    }
    private static int[][] stacks(DataInputStream in, int size) throws IOException {
        int[][] result = new int[size][];
        for (int i = 0; i < size; i++) result[i] = ints(in, count(in, 8));
        return result;
    }
    private static int[] ints(DataInputStream in, int size) throws IOException {
        int[] values = new int[size];
        for (int i = 0; i < size; i++) values[i] = in.readInt();
        return values;
    }
    private static int count(DataInputStream in, int max) throws IOException {
        int size = in.readInt();
        if (size < 0 || size > max) throw new IOException("Invalid worker response");
        return size;
    }
    private static void writePose(DataOutputStream out, Pose p) throws IOException {
        out.writeDouble(p.x()); out.writeDouble(p.y()); out.writeDouble(p.heading());
    }
    private static Pose readPose(DataInputStream in) throws IOException {
        return new Pose(in.readDouble(), in.readDouble(), in.readDouble());
    }
    private static void writePoses(DataOutputStream out, List<Pose> poses) throws IOException {
        out.writeInt(poses.size());
        for (var p : poses) writePose(out, p);
    }
    private static List<Pose> readPoses(DataInputStream in) throws IOException {
        var poses = new ArrayList<Pose>();
        for (int n = count(in, 1000); n > 0; n--) poses.add(readPose(in));
        return poses;
    }
}
