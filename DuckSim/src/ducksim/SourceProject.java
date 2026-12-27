package ducksim;

import java.io.IOException;
import java.nio.file.*;
import java.util.*;
import java.util.regex.Pattern;

/** The project manifest keeps desktop adapters and Android source roots separate. */
record SourceProject(Path manifest, String entry, List<Path> roots, Path entryFile, List<Path> libraries,
                     String name) {
    static final String MANIFEST = "ducksim.properties";
    private static final Pattern CLASS_NAME = Pattern.compile("[A-Za-z_$][\\w$]*(\\.[A-Za-z_$][\\w$]*)*");

    static List<SourceProject> alternatives(SourceProject selected) {
        var projects = new ArrayList<SourceProject>();
        projects.add(selected);
        try (var paths = Files.newDirectoryStream(selected.manifest().getParent(), "ducksim*.properties")) {
            for (Path path : paths) {
                String filename = path.getFileName().toString();
                if (path.equals(selected.manifest()) || !Files.isRegularFile(path)
                        || !(filename.equals(MANIFEST) || filename.startsWith("ducksim-"))) continue;
                try {
                    projects.add(open(path));
                } catch (IOException ignored) {
                    // A stale sibling configuration should not prevent the selected project from opening.
                }
            }
        } catch (IOException ignored) {
            // The selected project is usable even when directory listing is unavailable.
        }
        projects.sort(Comparator.comparing((SourceProject project) -> !project.manifest().endsWith(MANIFEST))
                .thenComparing(SourceProject::name));
        return List.copyOf(projects);
    }

    static SourceProject open(Path manifest) throws IOException {
        manifest = manifest.toAbsolutePath().normalize();
        var properties = new Properties();
        try (var reader = Files.newBufferedReader(manifest)) {
            properties.load(reader);
        } catch (IllegalArgumentException ex) {
            throw new IOException("Invalid project configuration: " + ex.getMessage(), ex);
        }
        String entry = properties.getProperty("entry", "").strip();
        if (!CLASS_NAME.matcher(entry).matches()) throw new IOException("Set entry to the simulator class name.");
        Path project = manifest.getParent().toRealPath();
        var roots = new LinkedHashSet<Path>();
        try {
            for (String value : properties.getProperty("sources", "").split(",")) {
                String path = value.strip();
                if (path.isEmpty()) continue;
                Path root = project.resolve(path).normalize().toRealPath();
                if (!root.startsWith(project) || !Files.isDirectory(root)) {
                    throw new IOException("Source roots must be directories inside the project: " + path);
                }
                roots.add(root);
            }
        } catch (InvalidPathException ex) {
            throw new IOException("Invalid source root: " + ex.getInput(), ex);
        }
        if (roots.isEmpty()) throw new IOException("Set sources to the comma-separated Java source folders.");
        String relative = entry.replace('.', '/') + ".java";
        var matches = new ArrayList<Path>();
        for (Path root : roots) {
            Path file = root.resolve(relative);
            if (Files.isRegularFile(file) && file.toRealPath().startsWith(root)) matches.add(file);
        }
        if (matches.size() != 1) throw new IOException("Expected exactly one " + relative + " in the source roots.");
        var libraries = new ArrayList<Path>();
        for (String value : properties.getProperty("libraries", "").split(",")) {
            if (value.isBlank()) continue;
            Path jar = project.resolve(value.strip()).normalize().toRealPath();
            if (!jar.startsWith(project) || !Files.isRegularFile(jar) || !jar.toString().endsWith(".jar")) {
                throw new IOException("Libraries must be JAR files inside the project: " + value);
            }
            libraries.add(jar);
        }
        String name = properties.getProperty("name", "").strip();
        if (name.isEmpty()) name = entry.substring(entry.lastIndexOf('.') + 1);
        return new SourceProject(manifest, entry, List.copyOf(roots), matches.getFirst(), List.copyOf(libraries), name);
    }
}
