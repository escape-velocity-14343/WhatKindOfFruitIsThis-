package ducksim;

import java.awt.*;
import java.awt.geom.*;
import javax.swing.*;
import com.pedropathing.math.Pose;
import java.util.List;

final class ArenaView extends JPanel {
    static final Color RED = new Color(255, 105, 120), BLUE = new Color(102, 172, 255);
    static final Color YELLOW = new Color(250, 196, 73), GREEN = new Color(106, 238, 181);
    static final Color TEXT = new Color(228, 237, 247), MUTED = new Color(147, 167, 188);
    static final Color BG = new Color(12, 19, 29), PANEL = new Color(21, 31, 45);
    Frame frame;
    boolean showRoute = true, showTrail = true;
    ArenaView() { setBackground(BG); setPreferredSize(new Dimension(720, 660)); }

    static Color side(int side) { return side < 0 ? YELLOW : side == 0 ? RED : BLUE; }

    @Override protected void paintComponent(Graphics graphics) {
        super.paintComponent(graphics);
        if (frame == null) return;
        var g = (Graphics2D) graphics.create();
        g.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
        g.setPaint(new GradientPaint(0, 0, new Color(21, 33, 48), 0, getHeight(), BG));
        g.fillRect(0, 0, getWidth(), getHeight());
        double size = Math.min(getWidth() - 115, getHeight() - 82);
        if (size < 100) { g.dispose(); return; }
        double left = (getWidth() - size) / 2, top = (getHeight() - size) / 2;
        double scale = size / 144;
        g.translate(left, top);
        g.scale(scale, scale);
        for (int row = 0; row < 6; row++) for (int col = 0; col < 6; col++) {
            g.setColor((row + col) % 2 == 0 ? new Color(38, 52, 69) : new Color(34, 47, 63));
            g.fill(new Rectangle2D.Double(col * 24, row * 24, 24, 24));
            g.setColor(new Color(56, 71, 89));
            g.setStroke(new BasicStroke(.2f));
            g.draw(new Rectangle2D.Double(col * 24, row * 24, 24, 24));
        }
        g.setStroke(new BasicStroke(.5f, BasicStroke.CAP_BUTT, BasicStroke.JOIN_MITER, 10, new float[]{1.4f, 1.5f}, 0));
        g.setColor(new Color(108, 122, 144));
        g.draw(new Line2D.Double(72, 0, 72, 144));
        g.setStroke(new BasicStroke(.65f));
        for (int s = 0; s < 2; s++) {
            var zone = Field.loading(s);
            g.setColor(alpha(side(s), 55));
            g.fill(screen(zone));
            g.setColor(side(s));
            g.draw(screen(zone));
            g.fill(screen(Field.garden(s)));
            double lx = s == 0 ? -7.5 : 151.5;
            label(g, "LOAD", zone.getCenterX(), 144 - zone.getCenterY(), 1.8f, side(s));
            label(g, s == 0 ? "RED" : "BLUE", lx, 66, 2.25f, side(s));
            label(g, "NECTAR", lx, 70, 1.65f, MUTED);
            for (int i = 0; i < frame.nectar()[s]; i++) circle(g, lx, 74 + i * 2.8, 1.05, side(s));
        }
        g.setColor(new Color(122, 143, 165));
        g.setStroke(new BasicStroke(1.15f));
        g.draw(new Rectangle2D.Double(0, 0, 144, 144));
        for (int i = 0; i <= 6; i++) {
            label(g, "" + i * 24, i * 24, 149.5, 2.35f, MUTED);
            label(g, "" + i * 24, -5.7, 144 - i * 24, 2.1f, MUTED);
        }
        label(g, "AUDIENCE  /  X →", 72, 155, 2.2f, MUTED);
        label(g, "BIOBUZZ  /  Y ↑", 72, -5.5, 2.4f, TEXT);
        drawStructures(g);
        if (showRoute) drawLine(g, frame.route(), GREEN, true);
        if (showTrail) drawLine(g, frame.trail(), YELLOW, false);
        for (var piece : frame.pieces()) {
            double y = 144 - piece.y();
            double h = piece.z() * .10;
            double radius = PiecePhysics.radius(piece.kind());
            circle(g, piece.x() + .35, y + .4, radius + .34, new Color(0, 0, 0, h > .1 ? 95 : 65));
            g.setPaint(new RadialGradientPaint((float) (piece.x() - .25), (float) (y - h - .35), (float) radius,
                    new float[]{0f, .65f, 1f}, new Color[]{side(piece.kind()).brighter(), side(piece.kind()), side(piece.kind()).darker()}));
            g.fill(new Ellipse2D.Double(piece.x() - radius, y - h - radius, 2 * radius, 2 * radius));
        }
        drawRobot(g);
        g.dispose();
    }
    private void drawStructures(Graphics2D g) {
        g.setColor(new Color(72, 88, 107));
        g.fill(screen(Field.FRAME));
        g.setStroke(new BasicStroke(.6f));
        g.setColor(new Color(151, 168, 191));
        g.draw(screen(Field.FRAME));
        for (int i = 0; i < 4; i++) {
            HiveCell cell = HiveCell.at(i, frame.cellRaised(i));
            double x = cell.x(), y = 144 - cell.yAt(HiveCell.HEIGHT / 2, HiveCell.DEPTH / 2);
            int s = i / 2;
            boolean active = i % 2 == frame.tips()[s] % 2;
            var box = new RoundRectangle2D.Double(x - HiveCell.WIDTH / 2, y - 6, HiveCell.WIDTH, 12, 2, 2);
            g.setColor(alpha(side(s), active ? 106 : 35));
            g.fill(box);
            g.setColor(alpha(side(s), active ? 255 : 125));
            g.draw(box);
            label(g, active ? "CELL " + frame.cellPieces()[s].length : "CELL", x, y + .45, 2.35f, TEXT);
        }
        for (int i = 0; i < 4; i++) {
            double x = Field.FLOWERS[i][0], y = 144 - Field.FLOWERS[i][1];
            int owner = frame.flowerOwner()[i];
            circle(g, x, y, 3.3, owner < 0 ? GREEN : side(owner));
            circle(g, x, y, 2.35, BG);
            label(g, Integer.toString(frame.flowerPieces()[i].length), x, y + .7, 2.45f, TEXT);
        }
    }
    private void drawRobot(Graphics2D g) {
        Pose p = frame.pose();
        var robot = (Graphics2D) g.create();
        robot.translate(p.x(), 144 - p.y());
        robot.rotate(-p.heading());
        robot.scale(frame.chassis().length() / 17, frame.chassis().width() / 17);
        robot.setColor(new Color(0, 0, 0, 90));
        robot.fill(new RoundRectangle2D.Double(-7, -7, 18, 18, 3, 3));
        robot.setColor(side(frame.side()));
        robot.fill(new RoundRectangle2D.Double(-8.5, -8.5, 17, 17, 2.4, 2.4));
        robot.setColor(PANEL);
        robot.fill(new RoundRectangle2D.Double(-7.5, -7.5, 15, 15, 1.6, 1.6));
        for (int x : new int[]{-6, 3}) for (int y : new int[]{-8, 6}) {
            robot.setColor(new Color(104, 128, 153));
            robot.fill(new RoundRectangle2D.Double(x, y, 3.1, 2, .6, .6));
        }
        robot.setColor(YELLOW);
        robot.setStroke(new BasicStroke(.9f, BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
        robot.draw(new Line2D.Double(-3.5, 0, 5.3, 0));
        robot.draw(new Line2D.Double(2.5, -2.7, 5.3, 0));
        robot.draw(new Line2D.Double(2.5, 2.7, 5.3, 0));
        var turret = (Graphics2D) robot.create();
        turret.rotate(-frame.turretYaw());
        turret.setColor(GREEN);
        turret.setStroke(new BasicStroke(.9f, BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
        turret.draw(new Line2D.Double(0, 0, 10.8, 0));
        circle(turret, 0, 0, 1.2, GREEN);
        turret.dispose();
        robot.setColor(frame.intakeRunning() ? GREEN : MUTED);
        robot.setStroke(new BasicStroke(1.8f, BasicStroke.CAP_BUTT, BasicStroke.JOIN_ROUND));
        double axle = ChassisProfile.STANDARD.intakeAxle();
        robot.draw(new Line2D.Double(axle, -World.HALF, axle, World.HALF));
        if (frame.rampProgress() > .01) {
            double reach = frame.chassis().loweredReach() / frame.chassis().halfLength() * World.HALF;
            reach = World.HALF + (reach - World.HALF) * frame.rampProgress();
            double y = frame.chassis().rampWidth() / frame.chassis().width() * World.HALF;
            robot.setColor(MUTED);
            robot.setStroke(new BasicStroke(.55f));
            robot.draw(new Line2D.Double(World.HALF, y, reach, y));
            robot.draw(new Line2D.Double(World.HALF, -y, reach, -y));
        }
        if (frame.flowerLift() > World.LIFT_HOME + .1) {
            robot.setColor(GREEN);
            double reach = 8.5 + 2.9 * (frame.flowerLift() - World.LIFT_HOME)
                    / (World.LIFT_RELEASE - World.LIFT_HOME);
            robot.draw(new Line2D.Double(8, 0, reach, 0));
            circle(robot, reach, 0, .75, GREEN);
        }
        robot.dispose();
    }
    private static void drawLine(Graphics2D g, List<Pose> points, Color color, boolean dashed) {
        if (points.size() < 2) return;
        var path = new Path2D.Double();
        var first = points.getFirst();
        path.moveTo(first.x(), 144 - first.y());
        for (var p : points) path.lineTo(p.x(), 144 - p.y());
        g.setColor(alpha(color, dashed ? 220 : 168));
        g.setStroke(dashed ? new BasicStroke(.65f, 1, 1, 10, new float[]{1.8f, 1.35f}, 0)
                : new BasicStroke(.58f, 1, 1));
        g.draw(path);
    }
    private static Color alpha(Color color, int alpha) {
        return new Color(color.getRed(), color.getGreen(), color.getBlue(), alpha);
    }
    private static Shape screen(Rectangle2D r) {
        return new Rectangle2D.Double(r.getX(), 144 - r.getMaxY(), r.getWidth(), r.getHeight());
    }
    private static void circle(Graphics2D g, double x, double y, double radius, Color color) {
        g.setColor(color);
        g.fill(new Ellipse2D.Double(x - radius, y - radius, radius * 2, radius * 2));
    }
    private static void label(Graphics2D g, String text, double x, double baseline, float size, Color color) {
        g.setFont(new Font(Font.SANS_SERIF, Font.BOLD, 1).deriveFont(size));
        g.setColor(color);
        g.drawString(text, (float) (x - g.getFontMetrics().stringWidth(text) / 2.0), (float) baseline);
    }
}
