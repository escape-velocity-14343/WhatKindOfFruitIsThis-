package ducksim;

import java.io.DataInputStream;
import java.io.DataOutputStream;
import java.io.IOException;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;

final class Benchmark {
    private record Stats(int count, double mean, double p50, double p95, double p99, double max) {
        static Stats of(List<Double> values) {
            double[] sorted = values.stream().mapToDouble(Double::doubleValue).sorted().toArray();
            if (sorted.length == 0) throw new IllegalStateException("No loop samples were collected.");
            return new Stats(sorted.length, java.util.Arrays.stream(sorted).average().orElseThrow(),
                    percentile(sorted, .5), percentile(sorted, .95), percentile(sorted, .99), sorted[sorted.length - 1]);
        }
        private static double percentile(double[] sorted, double percentile) {
            return sorted[(int) Math.ceil(percentile * sorted.length) - 1];
        }
        String json() {
            return String.format(Locale.ROOT,
                    "{\"count\":%d,\"mean\":%.6f,\"p50\":%.6f,\"p95\":%.6f,\"p99\":%.6f,\"max\":%.6f}",
                    count, mean, p50, p95, p99, max);
        }
    }

    private record Settings(Mode mode, double warmup, double duration, int period, int jitter, double latency) {
        static Settings parse(String[] args) {
            if (args.length < 2 || args.length % 2 != 0) {
                throw new IllegalArgumentException("Usage: --benchmark <project> [--warmup 8] [--seconds 40] "
                        + "[--loop-ms 20] [--jitter-ms 0] [--bus-ms 2] [--mode teleop|auto]");
            }
            var options = new HashMap<String, Double>();
            Mode mode = Mode.TELEOP;
            boolean modeGiven = false;
            for (int i = 2; i < args.length; i += 2) {
                String name = args[i];
                if (name.equals("--mode") && !modeGiven) {
                    mode = switch (args[i + 1].toLowerCase(Locale.ROOT)) {
                        case "teleop" -> Mode.TELEOP;
                        case "auto" -> Mode.AUTO;
                        default -> throw new IllegalArgumentException("Benchmark mode must be auto or teleop.");
                    };
                    modeGiven = true;
                    continue;
                }
                if (!List.of("--warmup", "--seconds", "--loop-ms", "--jitter-ms", "--bus-ms").contains(name)
                        || options.putIfAbsent(name, Double.parseDouble(args[i + 1])) != null) {
                    throw new IllegalArgumentException("Unknown or repeated benchmark option: " + name);
                }
            }
            double warmup = options.getOrDefault("--warmup", mode == Mode.AUTO ? 2.0 : 8.0);
            double duration = options.getOrDefault("--seconds", mode == Mode.AUTO ? 27.0 : 40.0);
            double period = options.getOrDefault("--loop-ms", 20.0);
            double jitter = options.getOrDefault("--jitter-ms", 0.0);
            double latency = options.getOrDefault("--bus-ms", 2.0);
            if (!(warmup >= 0 && duration >= 1 && duration + warmup <= (mode == Mode.AUTO ? 30 : 119)
                    && period == (int) period && period >= 5 && period <= 100
                    && jitter == (int) jitter && jitter >= 0 && jitter <= 25 && latency >= 0 && latency <= 25)) {
                throw new IllegalArgumentException("Use at least 1 measured second and stay within the selected mode; "
                        + "loop 5–100 ms, jitter 0–25 ms, bus 0–25 ms.");
            }
            return new Settings(mode, warmup, duration, (int) period, (int) jitter, latency);
        }
    }

    static void run(String[] args) throws Exception {
        Settings settings = Settings.parse(args);
        Path path = Path.of(args[1]);
        if (Files.isDirectory(path)) path = path.resolve(SourceProject.MANIFEST);
        SourceProject project = SourceProject.open(path);
        Path temp = Files.createTempDirectory("ducksim-benchmark-");
        Process child = null;
        try {
            Path output = temp.resolve("report.json");
            Path classes = Files.createDirectory(temp.resolve("classes"));
            var runSettings = new RunSession.Settings(settings.mode, 0, settings.period, settings.jitter, settings.latency);
            child = RunSession.worker("--benchmark-worker", project, project.entryFile(), classes, runSettings)
                    .redirectOutput(output.toFile()).redirectError(ProcessBuilder.Redirect.INHERIT).start();
            try (var input = new DataOutputStream(child.getOutputStream())) {
                input.writeDouble(settings.warmup);
                input.writeDouble(settings.duration);
            }
            if (!child.waitFor(45, TimeUnit.SECONDS)) throw new IOException("Benchmark worker timed out.");
            if (child.exitValue() != 0) throw new IOException("Benchmark failed. See the worker diagnostics above.");
            System.out.print(Files.readString(output, StandardCharsets.UTF_8));
        } finally {
            if (child != null && child.isAlive()) {
                child.descendants().forEach(ProcessHandle::destroyForcibly);
                child.destroyForcibly();
                child.waitFor(2, TimeUnit.SECONDS);
            }
            try (var files = Files.walk(temp)) {
                for (Path item : files.sorted(Comparator.reverseOrder()).toList()) Files.deleteIfExists(item);
            }
        }
    }

    static void measure(World world, Program program, String entry, double warmup, double duration,
                        PrintStream output) {
        var intervals = new ArrayList<Double>();
        var callback = new ArrayList<Double>();
        var bus = new ArrayList<Double>();
        var work = new ArrayList<Double>();
        int deadlineMisses = 0;
        int movingSamples = 0;
        double distance = 0;
        int steps = (int) Math.round((warmup + duration) / World.STEP);
        for (int i = 0; i < steps; i++) {
            long previous = world.controlLoops;
            double start = world.elapsed;
            var before = world.pose;
            world.step(program, input(start));
            if (start + 1e-9 >= warmup) distance += before.distance(world.pose);
            if (world.controlLoops == previous || start + 1e-9 < warmup || previous == 0) continue;
            double busMs = world.ioTime * 1000;
            double workMs = world.callbackMs + busMs;
            intervals.add(world.loopSeconds * 1000);
            callback.add(world.callbackMs);
            bus.add(busMs);
            work.add(workMs);
            if (world.velocity.linSpeed() > 1) movingSamples++;
            if (workMs > world.nominalLoop * 1000 + 1e-9) deadlineMisses++;
        }
        if (world.phase != Phase.FINISHED) program.stop(world.robot);
        output.printf(Locale.ROOT, """
                {
                  "schema": 1,
                  "entry": "%s",
                  "scenario": "%s",
                  "warmup_seconds": %.3f,
                  "measured_seconds": %.3f,
                  "target_loop_ms": %.3f,
                  "jitter_ms": %.3f,
                  "hub_transaction_ms": %.3f,
                  "samples_over_target_work_budget": %d,
                  "motion": {"distance_in": %.4f, "moving_samples": %d, "final_pose_in_rad": [%.4f, %.4f, %.4f]},
                  "outcome": {"field_contacts": %d, "red_hive_tips": %d, "blue_hive_tips": %d,
                              "flower_pieces_remaining": [%d, %d, %d, %d], "parked": %s},
                  "desktop_callback_ms": %s,
                  "simulated_bus_ms": %s,
                  "callback_plus_bus_ms": %s,
                  "simulated_loop_interval_ms": %s
                }
                """, entry, world.mode == Mode.AUTO ? "autonomous-red-v1" : "teleop-drive-replay-v1",
                warmup, duration, world.nominalLoop * 1000, world.jitter * 1000,
                world.simulatedLatencyMs, deadlineMisses, distance, movingSamples, world.pose.x(), world.pose.y(),
                world.pose.heading(), world.impacts, world.tips[0], world.tips[1],
                world.flowers.get(0).size(), world.flowers.get(1).size(), world.flowers.get(2).size(),
                world.flowers.get(3).size(), world.parked(), Stats.of(callback).json(), Stats.of(bus).json(),
                Stats.of(work).json(), Stats.of(intervals).json());
    }

    private static Controls input(double seconds) {
        double cycle = seconds % 8;
        if (cycle >= 7) return Controls.NONE;
        double angle = seconds * Math.PI / 2;
        return new Controls(.43 * Math.sin(angle), .37 * Math.sin(angle * .5),
                .23 * Math.cos(angle * .5), false, false, false, false, false);
    }
}
