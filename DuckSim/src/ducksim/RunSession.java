package ducksim;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.*;
import java.util.Comparator;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;
import java.util.function.Consumer;

final class RunSession implements Runnable {
    record Settings(Mode mode, int side, int cadence, int jitter, double latency) {}
    final String source;
    final Path projectManifest;
    final Settings settings;
    final Consumer<String> console;
    volatile Frame frame;
    volatile Controls input = Controls.NONE;
    volatile boolean paused, step, closed;
    volatile String status = "Building Java program…";
    volatile long heartbeat = System.nanoTime();
    private volatile Process process;

    RunSession(String source, Settings settings, Consumer<String> console) {
        this(source, null, settings, console);
    }

    RunSession(String source, Path projectManifest, Settings settings, Consumer<String> console) {
        this.source = source;
        this.projectManifest = projectManifest;
        this.settings = settings;
        this.console = console;
    }

    @Override public void run() {
        Path directory = null;
        try {
            directory = Files.createTempDirectory("ducksim-run-");
            SourceProject project = projectManifest == null ? null : SourceProject.open(projectManifest);
            Path file = project == null
                    ? Files.writeString(directory.resolve("RobotCode.java"), source, StandardCharsets.UTF_8)
                    : project.entryFile();
            Path classes = Files.createDirectory(directory.resolve("classes"));
            process = worker("--worker", project, file, classes, settings).start();
            if (closed) return;
            var log = Thread.ofVirtual().start(this::readLog);
            try (var in = new DataInputStream(new BufferedInputStream(process.getInputStream()));
                 var out = new DataOutputStream(new BufferedOutputStream(process.getOutputStream()))) {
                frame = Frame.read(in);
                heartbeat = System.nanoTime();
                status = "Running";
                long nextFrame = System.nanoTime();
                while (!closed && frame.phase() != Phase.FINISHED) {
                    boolean single = step;
                    if (!paused || single) {
                        step = false;
                        heartbeat = System.nanoTime();
                        out.writeByte(single && paused ? 1 : 4);
                        Worker.writeControls(out, input);
                        frame = Frame.read(in);
                    }
                    heartbeat = System.nanoTime();
                    nextFrame += 20_000_000L;
                    long remaining = nextFrame - System.nanoTime();
                    if (remaining > 0) TimeUnit.NANOSECONDS.sleep(remaining);
                    else if (remaining < -20_000_000) nextFrame = System.nanoTime();
                }
                if (!closed) status = "Run complete";
            } finally {
                if (closed) terminate();
                log.join(500);
            }
        } catch (Exception ex) {
            if (!closed) {
                status = frame == null ? "Build or startup failed" : "Program stopped with an error";
                if (!(ex instanceof EOFException)) console.accept(ex.toString());
            }
        } finally {
            terminate();
            if (directory != null) {
                try (var files = Files.walk(directory)) {
                    for (Path path : files.sorted(Comparator.reverseOrder()).toList()) Files.deleteIfExists(path);
                } catch (IOException ex) {
                    console.accept("Could not clean the temporary build: " + ex.getMessage());
                }
            }
        }
    }

    static ProcessBuilder worker(String operation, SourceProject project, Path file, Path classes, Settings settings) {
        String executable = System.getProperty("os.name").toLowerCase(Locale.ROOT).startsWith("windows")
                ? "java.exe" : "java";
        Path java = Path.of(System.getProperty("java.home"), "bin", executable);
        var command = new ArrayList<>(List.of(java.toString(), "-cp", System.getProperty("java.class.path"),
                "ducksim.App", operation, file.toString(), settings.mode().name(),
                Integer.toString(settings.side()), Integer.toString(settings.cadence()),
                Integer.toString(settings.jitter()), Double.toString(settings.latency()),
                classes.toString(), project == null ? "RobotCode" : project.entry()));
        if (project != null) {
            command.add(String.join(File.pathSeparator, project.roots().stream().map(Path::toString).toList()));
            project.libraries().forEach(path -> command.add(path.toString()));
        }
        return new ProcessBuilder(command);
    }

    private void readLog() {
        try (var reader = process.errorReader(StandardCharsets.UTF_8)) {
            for (String line; (line = reader.readLine()) != null; ) console.accept(World.limit(line, 500));
        } catch (IOException ignored) {
            // Closing the worker also closes its diagnostic stream.
        }
    }
    void close(String message) {
        status = message;
        closed = true;
        terminate();
    }
    private void terminate() {
        var existing = process;
        if (existing != null && existing.isAlive()) {
            existing.descendants().forEach(ProcessHandle::destroyForcibly);
            existing.destroyForcibly();
            try {
                existing.waitFor(500, TimeUnit.MILLISECONDS);
            } catch (InterruptedException ex) {
                Thread.currentThread().interrupt();
            }
        }
    }
}
