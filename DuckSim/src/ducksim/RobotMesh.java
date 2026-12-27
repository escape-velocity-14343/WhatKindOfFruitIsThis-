package ducksim;

import java.io.*;
import java.nio.*;
import java.nio.file.*;
import java.util.*;

record RobotMesh(String name, List<RobotMesh.Face> faces) {
    record Point(double x, double y, double z) {}
    record Face(Point a, Point b, Point c) {}
    enum Units {
        FIT("Fit to 17-inch footprint"), MM("Millimeters"), INCH("Inches");
        final String label;
        Units(String label) { this.label = label; }
        @Override public String toString() { return label; }
    }

    private static final int MAX_FACES = 120_000;
    static RobotMesh load(Path path, Units units, int rotation, boolean yUp) throws IOException {
        if (Files.size(path) > 32_000_000) throw new IOException("Export a simplified mesh under 32 MB.");
        String name = path.getFileName().toString();
        String lower = name.toLowerCase(Locale.ROOT);
        List<Face> raw;
        try {
            if (lower.endsWith(".stl")) raw = stl(Files.readAllBytes(path));
            else if (lower.endsWith(".obj")) raw = obj(path);
            else throw new IOException("Choose an STL or OBJ mesh.");
        } catch (IllegalArgumentException | IndexOutOfBoundsException ex) {
            throw new IOException("Invalid CAD mesh geometry.", ex);
        }
        if (raw.isEmpty()) throw new IOException("The mesh contains no triangles.");

        var oriented = new ArrayList<Face>(raw.size());
        double[] min = {Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY};
        double[] max = {Double.NEGATIVE_INFINITY, Double.NEGATIVE_INFINITY, Double.NEGATIVE_INFINITY};
        double angle = Math.toRadians(rotation), cos = Math.cos(angle), sin = Math.sin(angle);
        for (Face face : raw) {
            Point a = orient(face.a, cos, sin, yUp);
            Point b = orient(face.b, cos, sin, yUp);
            Point c = orient(face.c, cos, sin, yUp);
            oriented.add(new Face(a, b, c));
            for (Point p : new Point[]{a, b, c}) {
                double[] axes = {p.x, p.y, p.z};
                for (int i = 0; i < axes.length; i++) {
                    if (!Double.isFinite(axes[i])) throw new IOException("Mesh includes a nonfinite vertex.");
                    min[i] = Math.min(min[i], axes[i]);
                    max[i] = Math.max(max[i], axes[i]);
                }
            }
        }
        double width = Math.max(max[0] - min[0], max[1] - min[1]);
        if (!(width > 0) || !Double.isFinite(width)) throw new IOException("Mesh has no horizontal extent.");
        double scale = switch (units) {
            case FIT -> 17 / width;
            case MM -> 1 / 25.4;
            case INCH -> 1;
        };
        double height = (max[2] - min[2]) * scale;
        if (width * scale > 144 || height > 120 || !Double.isFinite(height)) {
            throw new IOException("Mesh exceeds the field size. Check the up axis and units.");
        }
        Point center = new Point(min[0] + (max[0] - min[0]) / 2,
                min[1] + (max[1] - min[1]) / 2, min[2]);
        return new RobotMesh(name, oriented.stream().map(face -> new Face(
                transform(face.a, center, scale), transform(face.b, center, scale),
                transform(face.c, center, scale))).toList());
    }
    private static Point orient(Point p, double cos, double sin, boolean yUp) {
        double y = yUp ? -p.z : p.y;
        return new Point(cos * p.x - sin * y, sin * p.x + cos * y, yUp ? p.y : p.z);
    }
    private static Point transform(Point p, Point center, double scale) {
        return new Point((p.x - center.x) * scale, (p.y - center.y) * scale, (p.z - center.z) * scale);
    }
    private static void add(List<Face> faces, Point a, Point b, Point c) throws IOException {
        if (faces.size() >= MAX_FACES) throw new IOException("Export a simplified mesh with at most 120,000 triangles.");
        faces.add(new Face(a, b, c));
    }
    private static List<Face> stl(byte[] data) throws IOException {
        var faces = new ArrayList<Face>();
        if (data.length >= 84) {
            ByteBuffer buffer = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
            int count = buffer.getInt(80);
            if (count >= 0 && 84L + 50L * count == data.length) {
                if (count > MAX_FACES) throw new IOException("Export a simplified mesh with at most 120,000 triangles.");
                buffer.position(84);
                for (int i = 0; i < count; i++) {
                    buffer.position(buffer.position() + 12);
                    add(faces, point(buffer), point(buffer), point(buffer));
                    buffer.getShort();
                }
                return faces;
            }
        }
        try (var reader = new BufferedReader(new InputStreamReader(new ByteArrayInputStream(data),
                java.nio.charset.StandardCharsets.US_ASCII))) {
            var vertices = new Point[3];
            int next = 0;
            boolean foundSolid = false;
            for (String line; (line = reader.readLine()) != null; ) {
                String stripped = line.strip();
                if (stripped.startsWith("solid")) foundSolid = true;
                String[] parts = stripped.split("\\s+", 5);
                if (!parts[0].equals("vertex")) continue;
                if (parts.length != 4) throw new IOException("Malformed ASCII STL vertex.");
                vertices[next++] = point(parts);
                if (next == 3) {
                    add(faces, vertices[0], vertices[1], vertices[2]);
                    next = 0;
                }
            }
            if (!foundSolid || next != 0) throw new IOException("Malformed STL mesh.");
        }
        return faces;
    }
    private static List<Face> obj(Path path) throws IOException {
        var points = new ArrayList<Point>();
        var faces = new ArrayList<Face>();
        try (var reader = Files.newBufferedReader(path)) {
            for (String line; (line = reader.readLine()) != null; ) {
                int comment = line.indexOf('#');
                if (comment >= 0) line = line.substring(0, comment);
                String[] fields = line.strip().split("\\s+");
                if (fields[0].equals("v")) {
                    if (points.size() >= 360_000 || fields.length < 4) throw new IOException("Too many or malformed OBJ vertices.");
                    points.add(point(fields));
                } else if (fields[0].equals("f")) {
                    if (fields.length < 4) throw new IOException("Malformed OBJ face.");
                    Point first = vertex(points, fields[1]), previous = vertex(points, fields[2]);
                    for (int i = 3; i < fields.length; i++) {
                        Point current = vertex(points, fields[i]);
                        add(faces, first, previous, current);
                        previous = current;
                    }
                }
            }
        }
        return faces;
    }
    private static Point vertex(List<Point> points, String field) {
        int delimiter = field.indexOf('/');
        int index = Integer.parseInt(delimiter < 0 ? field : field.substring(0, delimiter));
        return points.get(index < 0 ? points.size() + index : index - 1);
    }
    private static Point point(ByteBuffer buffer) {
        return new Point(buffer.getFloat(), buffer.getFloat(), buffer.getFloat());
    }
    private static Point point(String[] part) {
        return new Point(Double.parseDouble(part[1]), Double.parseDouble(part[2]), Double.parseDouble(part[3]));
    }
}
