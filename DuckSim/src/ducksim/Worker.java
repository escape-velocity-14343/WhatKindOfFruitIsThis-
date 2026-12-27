package ducksim;

import java.io.*;
import java.net.URLClassLoader;
import java.net.URL;
import java.nio.file.Path;
import java.util.ArrayList;
import javax.tools.ToolProvider;

final class Worker {
    static void run(String[] args) throws Exception {
        var output = System.out;
        var in = new DataInputStream(new BufferedInputStream(System.in));
        System.setOut(System.err);
        Path source = Path.of(args[1]).toAbsolutePath();
        Path classes = Path.of(args[7]).toAbsolutePath();
        String classPath = System.getProperty("java.class.path");
        var urls = new ArrayList<URL>();
        urls.add(classes.toUri().toURL());
        for (int i = 10; i < args.length; i++) {
            classPath += File.pathSeparator + args[i];
            urls.add(Path.of(args[i]).toUri().toURL());
        }
        var compiler = ToolProvider.getSystemJavaCompiler();
        if (compiler == null) throw new IllegalStateException("This runtime does not include a Java compiler.");
        int status = compiler.run(null, System.err, System.err, "-proc:none", "-encoding", "UTF-8",
                "-classpath", classPath, "-sourcepath",
                args.length > 9 ? args[9] : source.getParent().toString(), "-d", classes.toString(),
                source.toString());
        if (status != 0) throw new IllegalArgumentException("Java build failed");
        try (var loader = new URLClassLoader(urls.toArray(URL[]::new),
                Worker.class.getClassLoader())) {
            var type = loader.loadClass(args[8]).asSubclass(Program.class);
            Program program = type.getConstructor().newInstance();
            var world = new World(Mode.valueOf(args[2]), Integer.parseInt(args[3]),
                    Double.parseDouble(args[4]), Double.parseDouble(args[5]), Double.parseDouble(args[6]));
            world.init(program);
            if (args[0].equals("--benchmark-worker")) {
                Benchmark.measure(world, program, args[8], in.readDouble(), in.readDouble(), output);
                return;
            }
            var out = new DataOutputStream(new BufferedOutputStream(output));
            Frame.from(world).write(out);
            for (;;) {
                int steps = in.read();
                if (steps < 0) return;
                Controls controls = readControls(in);
                for (int i = 0; i < steps; i++) world.step(program, controls);
                Frame.from(world).write(out);
            }
        }
    }
    static void writeControls(DataOutputStream out, Controls c) throws IOException {
        out.writeDouble(c.forward()); out.writeDouble(c.left()); out.writeDouble(c.turn());
        out.writeBoolean(c.intake()); out.writeBoolean(c.launch()); out.writeBoolean(c.place());
        out.writeBoolean(c.drop()); out.writeBoolean(c.feed()); out.writeBoolean(c.lowerRamp()); out.flush();
    }
    private static Controls readControls(DataInputStream in) throws IOException {
        return new Controls(in.readDouble(), in.readDouble(), in.readDouble(), in.readBoolean(),
                in.readBoolean(), in.readBoolean(), in.readBoolean(), in.readBoolean(), in.readBoolean());
    }
}
