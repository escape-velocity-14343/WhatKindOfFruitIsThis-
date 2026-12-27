package ducksim;

import static ducksim.ArenaView.*;
import static ducksim.RobotMesh.Point;
import java.awt.*;
import java.awt.event.*;
import java.awt.geom.*;
import java.awt.image.BufferedImage;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import javax.swing.JPanel;

final class Arena3D extends JPanel {
    private record Surface(Color color, Point[] corners) {}
    private record Projected(double x, double y, double depth) {}
    private record Layer(Paint paint, Shape outline, double depth, boolean gamePiece) {
        Layer(Paint paint, Shape outline, double depth) { this(paint, outline, depth, false); }
    }
    private record Sphere(Point center, double radius, Color color) {}

    private static final Color STEEL = new Color(156, 164, 176), RAIL = new Color(165, 177, 190);
    private static final Color GLASS = new Color(179, 201, 222, 27), TIRE = new Color(23, 26, 34);
    private static final Color INTAKE_IDLE = new Color(186, 153, 55), ANODIZED = new Color(110, 83, 163);
    private static final double DEFAULT_AZIMUTH = .26, DEFAULT_ELEVATION = .76;
    private static final double[][] DIMPLES = {{-.44, -.50}, {.08, -.63}, {.53, -.40}, {-.68, .02},
            {-.17, -.14}, {.33, -.06}, {.69, .14}, {-.43, .42}, {.05, .45}, {.43, .50}};
    private final List<Surface> floor = new ArrayList<>(), fixtures = new ArrayList<>(), base = new ArrayList<>();
    private double azimuth = DEFAULT_AZIMUTH, elevation = DEFAULT_ELEVATION, zoom = 1;
    private int lastX, lastY;
    private BufferedImage shadowMask;
    Frame frame;
    RobotMesh mesh;
    boolean showRoute = true, showTrail = true;

    Arena3D() {
        setBackground(BG);
        setFocusable(true);
        buildField();
        MouseAdapter orbit = new MouseAdapter() {
            @Override public void mousePressed(MouseEvent e) {
                requestFocusInWindow();
                lastX = e.getX();
                lastY = e.getY();
                if (e.getClickCount() == 2) {
                    azimuth = DEFAULT_AZIMUTH;
                    elevation = DEFAULT_ELEVATION;
                    zoom = 1;
                    repaint();
                }
            }
            @Override public void mouseDragged(MouseEvent e) {
                azimuth = Math.IEEEremainder(azimuth + (lastX - e.getX()) * .008, 2 * Math.PI);
                elevation = World.clamp(elevation + (lastY - e.getY()) * .007, .22, 1.48);
                lastX = e.getX();
                lastY = e.getY();
                repaint();
            }
            @Override public void mouseWheelMoved(MouseWheelEvent e) {
                zoom = World.clamp(zoom * Math.pow(1.1, -e.getPreciseWheelRotation()), .55, 2.8);
                repaint();
            }
        };
        addMouseListener(orbit);
        addMouseMotionListener(orbit);
        addMouseWheelListener(orbit);
    }

    private void buildField() {
        box(base, -.8, -.8, -2.0, 145.6, 145.6, 1.9, new Color(83, 88, 102));
        for (int y = 0; y < 6; y++) {
            for (int x = 0; x < 6; x++) {
                int tone = 51 + Math.floorMod(x * 13 + y * 7, 5);
                plane(floor, x * Field.TILE, y * Field.TILE, Field.TILE, Field.TILE, 0,
                        new Color(tone, tone + 3, tone + 9));
            }
        }
        for (int side = 0; side < 2; side++) {
            var zone = Field.loading(side);
            var garden = Field.garden(side);
            Color tape = side(side);
            plane(floor, zone.x, zone.y, zone.width, .65, .03, tape);
            plane(floor, zone.x, zone.getMaxY() - .65, zone.width, .65, .03, tape);
            plane(floor, side == 0 ? zone.getMaxX() - .65 : zone.x, zone.y, .65, zone.height, .03, tape);
            plane(floor, garden.x, garden.y, garden.width, garden.height, .06, side(side));
        }
        for (int i = 0; i < 4; i++) {
            double[] center = Field.FLOWERS[i];
            cylinder(fixtures, center[0], center[1], 0, 4.6, 1.1, TIRE, 16);
            cylinder(fixtures, center[0], center[1], 1.1, 3.5, 1.0, YELLOW, 16);
            for (int k = 0; k < 4; k++) {
                double radians = Math.PI * k / 2 + Math.PI / 4;
                cylinder(fixtures, center[0] + 2.8 * Math.cos(radians), center[1] + 2.8 * Math.sin(radians),
                        2, .40, Field.FLOWER_OPENING - 2, new Color(56, 167, 104), 6);
            }
            ring(fixtures, center[0], center[1], Field.FLOWER_OPENING - 1.1, 2.5, 3.6, ANODIZED);
            ring(fixtures, center[0], center[1], Field.FLOWER_OPENING, 2.5, 3.75, YELLOW);
        }
        double lo = Field.FRAME.getMinX(), hi = Field.FRAME.getMaxX();
        double front = Field.FRAME.getMinY(), back = Field.FRAME.getMaxY();
        for (double x : new double[]{lo, hi}) {
            box(fixtures, x - 1, front - 1, 0, 2, back - front + 2, 1, STEEL);
            beam(fixtures, new Point(x, front, 0), new Point(x, 72, 44), 1.45, STEEL);
            beam(fixtures, new Point(x, back, 0), new Point(x, 72, 44), 1.45, STEEL);
        }
        for (double y : new double[]{front, back}) {
            beam(fixtures, new Point(lo, y, .65), new Point(hi, y, .65), 1.25, STEEL);
            beam(fixtures, new Point(lo, y, 1), new Point(hi, 72, 42), .85, STEEL);
        }
        box(fixtures, lo - 1, 71, 42, hi - lo + 2, 2, 3, STEEL);
        for (int i = 0; i < 4; i++) {
            double[] a = wallCorner(i), b = wallCorner((i + 1) % 4);
            for (int j = 0; j < 3; j++) {
                double x = a[0] + (b[0] - a[0]) * j / 3.0;
                double y = a[1] + (b[1] - a[1]) * j / 3.0;
                box(fixtures, x - .65, y - .65, 0, 1.3, 1.3, 11, RAIL);
            }
        }
    }

    @Override protected void paintComponent(Graphics graphics) {
        super.paintComponent(graphics);
        if (frame == null || getWidth() < 120 || getHeight() < 120) return;
        var g = (Graphics2D) graphics.create();
        g.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
        g.setPaint(new GradientPaint(0, 0, new Color(22, 34, 49), 0, getHeight(), BG));
        g.fillRect(0, 0, getWidth(), getHeight());
        var camera = new Camera(getWidth(), getHeight(), azimuth, elevation, zoom);
        drawLayers(g, camera, base);
        for (Surface tile : floor) {
            var layer = camera.project(tile);
            g.setPaint(layer.paint());
            g.fill(layer.outline());
        }
        drawTileSeams(g, camera);
        var scene = new ArrayList<>(fixtures);
        var pieces = new ArrayList<Sphere>();
        addWalls(scene);
        addHives(scene);
        addPieces(pieces);
        addRobot(scene);
        drawShadows(g, camera, scene);
        drawPath(g, camera, showRoute ? frame.route() : List.of(), GREEN, true);
        drawPath(g, camera, showTrail ? frame.trail() : List.of(), YELLOW, false);
        drawLayers(g, camera, scene, pieces);
        g.setFont(new Font(Font.SANS_SERIF, Font.PLAIN, 11));
        g.setColor(MUTED);
        g.drawString("Drag to orbit · Scroll to zoom · Double-click to reset", 13, getHeight() - 11);
        g.dispose();
    }

    private static void drawLayers(Graphics2D g, Camera camera, List<Surface> surfaces) {
        drawLayers(g, camera, surfaces, List.of());
    }
    private static void drawLayers(Graphics2D g, Camera camera, List<Surface> surfaces, List<Sphere> spheres) {
        var layers = new ArrayList<Layer>(surfaces.size() + spheres.size());
        for (Surface surface : surfaces) layers.add(camera.project(surface));
        for (Sphere sphere : spheres) layers.add(camera.project(sphere));
        layers.sort(Comparator.comparingDouble(Layer::depth).reversed());
        for (Layer layer : layers) {
            g.setPaint(layer.paint());
            g.fill(layer.outline());
            if (layer.gamePiece()) drawDimples(g, layer.outline().getBounds2D());
        }
    }

    private static void drawDimples(Graphics2D g, Rectangle2D bounds) {
        double radius = bounds.getWidth() / 2;
        if (radius < 2.5) return;
        for (double[] mark : DIMPLES) {
            double x = bounds.getCenterX() + mark[0] * radius;
            double y = bounds.getCenterY() + mark[1] * radius;
            double width = radius * (.25 - .09 * Math.abs(mark[0]));
            double height = radius * (.23 - .08 * Math.abs(mark[1]));
            g.setColor(new Color(255, 240, 197, 85));
            g.fill(new Ellipse2D.Double(x - width / 2, y - height / 4, width, height));
            g.setColor(new Color(16, 15, 20, 170));
            g.fill(new Ellipse2D.Double(x - width / 2, y - height / 2, width, height));
        }
    }

    private static void drawTileSeams(Graphics2D g, Camera camera) {
        var seams = new Path2D.Float();
        double[] teeth = {0, 0, .33, .33, -.33, -.33, 0, 0};
        for (int seam = 1; seam < 6; seam++) {
            for (boolean alongX : new boolean[]{false, true}) {
                for (int step = 0; step <= 144; step++) {
                    double across = seam * Field.TILE + teeth[step % teeth.length];
                    Projected p = camera.project(new Point(alongX ? step : across, alongX ? across : step, .01));
                    if (step == 0) seams.moveTo(p.x, p.y);
                    else seams.lineTo(p.x, p.y);
                }
            }
        }
        g.setColor(new Color(18, 20, 27, 195));
        g.setStroke(new BasicStroke((float) Math.max(.75, camera.scale * .1)));
        g.draw(seams);
    }

    private void drawShadows(Graphics2D g, Camera camera, List<Surface> scene) {
        int w = getWidth(), h = getHeight();
        if (shadowMask == null || shadowMask.getWidth() != w || shadowMask.getHeight() != h) {
            shadowMask = new BufferedImage(w, h, BufferedImage.TYPE_INT_ARGB_PRE);
        }
        Graphics2D mask = shadowMask.createGraphics();
        mask.setComposite(AlphaComposite.Clear);
        mask.fillRect(0, 0, w, h);
        mask.setComposite(AlphaComposite.SrcOver);
        mask.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
        var floorBounds = new ArrayList<Surface>(1);
        plane(floorBounds, 0, 0, Field.SIZE, Field.SIZE, 0, Color.BLACK);
        mask.clip(camera.project(floorBounds.getFirst()).outline());
        mask.setColor(new Color(9, 12, 20));
        var outline = new Path2D.Float();
        for (Surface surface : scene) {
            if (surface.color.getAlpha() < 180 || surface.corners.length > 64) continue;
            outline.reset();
            for (int i = 0; i < surface.corners.length; i++) {
                Point point = surface.corners[i];
                Projected p = camera.project(new Point(point.x() - .46 * point.z(), point.y() - .32 * point.z(), 0));
                if (i == 0) outline.moveTo(p.x, p.y);
                else outline.lineTo(p.x, p.y);
            }
            outline.closePath();
            mask.fill(outline);
        }
        mask.dispose();
        var composite = g.getComposite();
        g.setComposite(AlphaComposite.SrcOver.derive(.46f));
        g.drawImage(shadowMask, 0, 0, null);
        g.setComposite(composite);
        for (var piece : frame.pieces()) {
            double height = piece.z();
            shadow(g, camera, piece.x() - .46 * height, piece.y() - .32 * height,
                    PiecePhysics.radius(piece.kind()) + Math.min(2, height * .02), (int) (150 / (1 + height * .02)));
        }
    }

    private static void shadow(Graphics2D g, Camera camera, double x, double y, double radius, int opacity) {
        var p = camera.project(new Point(x, y, .1));
        double width = radius * camera.scale, depth = width * camera.rise;
        var shadow = (Graphics2D) g.create();
        shadow.translate(p.x, p.y);
        shadow.scale(width, depth);
        shadow.setPaint(new RadialGradientPaint(0, 0, 1, new float[]{0, .6f, 1},
                new Color[]{new Color(4, 12, 22, opacity), new Color(4, 12, 22, opacity / 2),
                        new Color(4, 12, 22, 0)}));
        shadow.fill(new Ellipse2D.Double(-1, -1, 2, 2));
        shadow.dispose();
    }

    private void addWalls(List<Surface> scene) {
        for (int i = 0; i < 4; i++) {
            double[] a = wallCorner(i), b = wallCorner((i + 1) % 4);
            for (int j = 0; j < 6; j++) {
                double u = j / 6.0, v = (j + 1) / 6.0;
                double x = a[0] + (b[0] - a[0]) * u, y = a[1] + (b[1] - a[1]) * u;
                double x2 = a[0] + (b[0] - a[0]) * v, y2 = a[1] + (b[1] - a[1]) * v;
                add(scene, GLASS, new Point(x, y, .6), new Point(x2, y2, .6),
                        new Point(x2, y2, 10), new Point(x, y, 10));
                beam(scene, new Point(x, y, .5), new Point(x2, y2, .5), .65, RAIL);
                beam(scene, new Point(x, y, 10.3), new Point(x2, y2, 10.3), .77, RAIL);
            }
        }
    }

    private void addHives(List<Surface> scene) {
        for (int i = 0; i < 4; i++) {
            int side = i / 2;
            HiveCell cell = HiveCell.at(i, frame.cellRaised(i));
            Color edge = side(side);
            Color panel = new Color(183, 202, 215, 42);
            double left = -HiveCell.WIDTH / 2, right = HiveCell.WIDTH / 2;
            Point a = cellPoint(cell, left, 0, 0), b = cellPoint(cell, right, 0, 0);
            Point c = cellPoint(cell, right, HiveCell.HEIGHT, 0), d = cellPoint(cell, left, HiveCell.HEIGHT, 0);
            Point e = cellPoint(cell, left, 0, HiveCell.DEPTH), f = cellPoint(cell, right, 0, HiveCell.DEPTH);
            Point g = cellPoint(cell, right, HiveCell.HEIGHT, HiveCell.DEPTH);
            Point h = cellPoint(cell, left, HiveCell.HEIGHT, HiveCell.DEPTH);
            add(scene, panel, a, b, f, e);
            add(scene, panel, b, c, g, f);
            add(scene, panel, c, d, h, g);
            add(scene, panel, d, a, e, h);
            add(scene, new Color(92, 109, 124, 105), e, f, g, h);
            beam(scene, a, b, .65, edge); beam(scene, b, c, .65, edge);
            beam(scene, c, d, .65, edge); beam(scene, d, a, .65, edge);
            beam(scene, e, f, .46, edge); beam(scene, f, g, .46, edge);
            beam(scene, g, h, .46, edge); beam(scene, h, e, .46, edge);
            beam(scene, new Point(cell.x(), HiveCell.PIVOT_Y, HiveCell.PIVOT_HEIGHT),
                    cellPoint(cell, 0, 0, HiveCell.DEPTH), 1.1, STEEL);
        }
    }

    private static Point cellPoint(HiveCell cell, double x, double lift, double depth) {
        return new Point(cell.x() + x, cell.yAt(lift, depth), cell.zAt(lift, depth));
    }

    private void addPieces(List<Sphere> pieces) {
        for (var p : frame.pieces()) {
            double radius = PiecePhysics.radius(p.kind());
            pieces.add(new Sphere(new Point(p.x(), p.y(), p.z() + radius), radius, side(p.kind())));
        }
        for (int i = 0; i < 4; i++) {
            var p = Field.FLOWERS[i];
            double height = Field.FLOWER_BASE;
            for (int kind : frame.flowerPieces()[i]) {
                double radius = PiecePhysics.radius(kind);
                pieces.add(new Sphere(new Point(p[0], p[1], height + radius), radius, side(kind)));
                height += 2 * radius;
            }
        }
    }

    private void addRobot(List<Surface> scene) {
        var p = frame.pose();
        Color paint = side(frame.side());
        if (mesh != null) {
            double cos = Math.cos(p.heading()), sin = Math.sin(p.heading());
            for (RobotMesh.Face face : mesh.faces()) {
                add(scene, paint, robotPoint(face.a(), p.x(), p.y(), cos, sin),
                        robotPoint(face.b(), p.x(), p.y(), cos, sin),
                        robotPoint(face.c(), p.x(), p.y(), cos, sin));
            }
            addTurret(scene, p, true);
            return;
        }
        var local = new ArrayList<Surface>();
        box(local, -8.5, -8.5, 1.2, 17, 17, 3, paint);
        box(local, -7, -7, 4.2, 14, 14, 1.35, new Color(43, 55, 69));
        box(local, -6.5, -4.5, 5.55, 8, 9, 5.2, STEEL);
        box(local, -6.1, -4.2, 10.75, 6.9, 8.4, .7, TIRE);
        box(local, 1.5, -3.2, 5.55, 5.4, 6.4, 1.8, ANODIZED);
        for (double edge : new double[]{-6.4, 6.4}) {
            beam(local, new Point(-7, edge, 4.6), new Point(5, edge, 4.6), .55, PALE);
            beam(local, new Point(-5, edge, 4.6), new Point(-2, edge, 10.4), .65, STEEL);
        }
        addFrontIntake(local);
        if (frame.flowerLift() > World.LIFT_HOME + .1) {
            box(local, 5.6, -.7, 4, 1.4, 1.4, frame.flowerLift() - 4, PALE);
            box(local, 6.0, -1.4, frame.flowerLift() - .6, 6.8, 2.8, .6, YELLOW);
        }
        for (int x : new int[]{-6, 6}) {
            for (int y : new int[]{-7, 7}) {
                box(local, x - 1.8, y - 1.15, 0, 3.6, 2.3, 3.7, TIRE);
                box(local, x - 1.25, y - 1.22, 1.7, 2.5, 2.44, .8, STEEL);
            }
        }
        double cos = Math.cos(p.heading()), sin = Math.sin(p.heading());
        for (Surface s : local) {
            Point[] points = s.corners().clone();
            for (int i = 0; i < points.length; i++) {
                Point point = points[i];
                points[i] = robotPoint(new Point(point.x() * frame.chassis().length() / 17,
                        point.y() * frame.chassis().width() / 17, point.z()), p.x(), p.y(), cos, sin);
            }
            add(scene, s.color(), points);
        }
        if (frame.rampProgress() > .01) {
            double front = frame.chassis().halfLength();
            double reach = front + (frame.chassis().loweredReach() - front) * frame.rampProgress();
            for (double y : new double[]{-frame.chassis().rampWidth() / 2, frame.chassis().rampWidth() / 2}) {
                Point a = robotPoint(new Point(front, y, 3), p.x(), p.y(), cos, sin);
                Point b = robotPoint(new Point(reach, y, .8), p.x(), p.y(), cos, sin);
                beam(scene, a, b, .55, STEEL);
            }
        }
        addTurret(scene, p, false);
    }

    private void addFrontIntake(List<Surface> scene) {
        double axle = ChassisProfile.STANDARD.intakeAxle(), width = ChassisProfile.STANDARD.halfWidth();
        double radius = World.INTAKE_RADIUS, height = 1.6;
        double angle = frame.intakeRunning() ? frame.elapsed() * 21 : 0;
        Color rubber = frame.intakeRunning() ? YELLOW : INTAKE_IDLE;
        for (int i = 0; i < 12; i++) {
            double a = angle + 2 * Math.PI * i / 12, b = angle + 2 * Math.PI * (i + 1) / 12;
            double ax = axle + radius * Math.cos(a), az = height + radius * Math.sin(a);
            double bx = axle + radius * Math.cos(b), bz = height + radius * Math.sin(b);
            Point leftA = new Point(ax, width, az), leftB = new Point(bx, width, bz);
            Point rightA = new Point(ax, -width, az), rightB = new Point(bx, -width, bz);
            for (int strip = 0; strip < 9; strip++) {
                double lo = -width + 2 * width * strip / 9;
                double hi = -width + 2 * width * (strip + 1) / 9;
                Color section = strip % 2 == 0 ? rubber : TIRE;
                add(scene, section, new Point(ax, lo, az), new Point(ax, hi, az),
                        new Point(bx, hi, bz), new Point(bx, lo, bz));
            }
            add(scene, STEEL, leftA, leftB, new Point(axle, width, height));
            add(scene, STEEL, rightB, rightA, new Point(axle, -width, height));
        }
        for (double y : new double[]{-width, width}) {
            beam(scene, new Point(7.1, y, 3.05), new Point(axle, y, height), .55, STEEL);
        }
    }

    private void addTurret(List<Surface> scene, com.pedropathing.math.Pose pose, boolean mesh) {
        double heading = pose.heading() + frame.turretYaw();
        double cos = Math.cos(heading), sin = Math.sin(heading);
        double x = pose.x(), y = pose.y();
        if (!mesh) cylinder(scene, x, y, 9.9, 3.15, 2.1, STEEL, 14);
        beam(scene, new Point(x, y, 12.3),
                new Point(x + World.TURRET_MUZZLE * cos, y + World.TURRET_MUZZLE * sin, World.TURRET_HEIGHT),
                mesh ? 1.4 : 2.3, GREEN);
    }

    private static final Color PALE = new Color(213, 224, 237);
    private static Point robotPoint(Point p, double x, double y, double cos, double sin) {
        return new Point(x + p.x() * cos - p.y() * sin, y + p.x() * sin + p.y() * cos, p.z());
    }
    private static double[] wallCorner(int index) {
        return switch (index) { case 0 -> new double[]{0, 0}; case 1 -> new double[]{144, 0};
            case 2 -> new double[]{144, 144}; default -> new double[]{0, 144}; };
    }
    private static void drawPath(Graphics2D g, Camera camera, List<com.pedropathing.math.Pose> poses,
                                 Color color, boolean target) {
        if (poses.size() < 2) return;
        var line = new Path2D.Double();
        for (int i = 0; i < poses.size(); i++) {
            var pose = poses.get(i);
            var point = camera.project(new Point(pose.x(), pose.y(), .15));
            if (i == 0) line.moveTo(point.x, point.y);
            else line.lineTo(point.x, point.y);
        }
        g.setColor(color);
        g.setStroke(target ? new BasicStroke(2, 1, 1, 10, new float[]{6, 5}, 0) : new BasicStroke(2, 1, 1));
        g.draw(line);
    }
    private static void add(List<Surface> out, Color paint, Point... p) {
        out.add(new Surface(paint, p));
    }
    private static void plane(List<Surface> o, double x, double y, double w, double d, double z, Color color) {
        add(o, color, new Point(x, y, z), new Point(x+w, y, z), new Point(x+w, y+d, z), new Point(x, y+d, z));
    }
    private static void box(List<Surface> o, double x, double y, double z,
                            double w, double d, double h, Color color) {
        prism(o, color, new Point(x, y, z), new Point(x+w, y, z), new Point(x+w, y+d, z), new Point(x, y+d, z),
                new Point(x, y, z+h), new Point(x+w, y, z+h), new Point(x+w, y+d, z+h), new Point(x, y+d, z+h));
    }
    private static void prism(List<Surface> o, Color color, Point a, Point b, Point c, Point d,
                              Point e, Point f, Point g, Point h) {
        add(o, color, a, d, c, b); add(o, color, e, f, g, h);
        add(o, color, a, b, f, e); add(o, color, b, c, g, f);
        add(o, color, c, d, h, g); add(o, color, d, a, e, h);
    }
    private static void beam(List<Surface> o, Point a, Point b, double width, Color color) {
        double dx = b.x() - a.x(), dy = b.y() - a.y(), dz = b.z() - a.z();
        double horizontal = Math.hypot(dx, dy), length = Math.hypot(horizontal, dz);
        if (length == 0) return;
        Point u = horizontal > 0 ? new Point(-dy / horizontal, dx / horizontal, 0) : new Point(1, 0, 0);
        Point v = new Point(-dz * u.y() / length, dz * u.x() / length,
                (dx * u.y() - dy * u.x()) / length);
        double half = width / 2;
        prism(o, color, offset(a, u, v, -half, -half), offset(a, u, v, half, -half),
                offset(a, u, v, half, half), offset(a, u, v, -half, half),
                offset(b, u, v, -half, -half), offset(b, u, v, half, -half),
                offset(b, u, v, half, half), offset(b, u, v, -half, half));
    }
    private static Point offset(Point a, Point u, Point v, double s, double t) {
        return new Point(a.x() + s*u.x() + t*v.x(), a.y() + s*u.y() + t*v.y(), a.z() + s*u.z() + t*v.z());
    }
    private static Point radial(double x, double y, double z, double r, double a) {
        return new Point(x + r * Math.cos(a), y + r * Math.sin(a), z);
    }
    private static void cylinder(List<Surface> o, double x, double y, double z,
                                 double r, double height, Color color, int sides) {
        var top = new Point[sides];
        for (int i = 0; i < sides; i++) {
            double a = 2 * Math.PI * i / sides, b = 2 * Math.PI * (i + 1) / sides;
            top[i] = radial(x, y, z + height, r, a);
            add(o, color, radial(x, y, z, r, a), radial(x, y, z, r, b),
                    radial(x, y, z+height, r, b), top[i]);
        }
        add(o, color, top);
    }
    private static void ring(List<Surface> o, double x, double y, double z, double lo, double hi, Color color) {
        for (int i = 0; i < 16; i++) {
            double a = Math.PI * i / 8, b = Math.PI * (i+1) / 8;
            add(o, color, radial(x, y, z, hi, a), radial(x, y, z, hi, b),
                    radial(x, y, z, lo, b), radial(x, y, z, lo, a));
        }
    }
    private static Color tint(Color color, double f) {
        return new Color((int) (f * color.getRed()), (int) (f * color.getGreen()),
                (int) (f * color.getBlue()), color.getAlpha());
    }
    private static Color shade(Color color, Point[] p) {
        Point a = p[0], b = p[1], c = p[2];
        double ux = b.x()-a.x(), uy = b.y()-a.y(), uz = b.z()-a.z();
        double vx = c.x()-a.x(), vy = c.y()-a.y(), vz = c.z()-a.z();
        double nx = uy*vz - uz*vy, ny = uz*vx - ux*vz, nz = ux*vy - uy*vx;
        double magnitude = Math.sqrt(nx*nx + ny*ny + nz*nz);
        return magnitude == 0 || color.getAlpha() < 255 ? color
                : tint(color, .57 + .43 * Math.min(1, Math.abs((.34*nx - .28*ny + .9*nz) / magnitude)));
    }

    private static final class Camera {
        final double cos, sin, rise, fall, scale, cx, cy;
        Camera(int w, int h, double azimuth, double elevation, double zoom) {
            cos = Math.cos(azimuth);
            sin = Math.sin(azimuth);
            rise = Math.sin(elevation);
            fall = Math.cos(elevation);
            double span = 144 * (Math.abs(cos) + Math.abs(sin));
            scale = Math.min((w - 32) / span, (h - 35) / (span * rise + 48 * fall)) * zoom;
            cx = w / 2.0;
            cy = h / 2.0 + 15 * scale * fall;
        }
        Projected project(Point p) {
            double x = p.x() - 72, y = p.y() - 72;
            double away = y * cos - x * sin;
            return new Projected(cx + scale * (x * cos + y * sin),
                    cy - scale * (rise * away + fall * p.z()), fall * away - rise * p.z());
        }
        Layer project(Surface surface) {
            var outline = new Path2D.Float();
            double depth = 0;
            for (int i = 0; i < surface.corners().length; i++) {
                Projected p = project(surface.corners()[i]);
                if (i == 0) outline.moveTo(p.x, p.y);
                else outline.lineTo(p.x, p.y);
                depth += p.depth;
            }
            outline.closePath();
            return new Layer(shade(surface.color(), surface.corners()), outline, depth / surface.corners().length);
        }
        Layer project(Sphere sphere) {
            Projected point = project(sphere.center);
            float r = (float) (sphere.radius * scale);
            var color = sphere.color;
            var fill = new RadialGradientPaint((float) (point.x - .30 * r), (float) (point.y - .34 * r), r * 1.4f,
                    new float[]{0, .45f, 1}, new Color[]{color.brighter(), color, tint(color, .42)});
            return new Layer(fill, new Ellipse2D.Double(point.x - r, point.y - r, r * 2, r * 2), point.depth, true);
        }
    }
}
