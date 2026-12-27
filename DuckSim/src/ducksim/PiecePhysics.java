package ducksim;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import java.util.List;

/** Rigid sphere contacts with the floor, boards, robot and other scoring pieces. */
final class PiecePhysics {
    static final double GRAVITY = 386.09;
    private static final double FLOOR_BOUNCE = .31, BOARD_BOUNCE = .54;
    private static final double WALL_HEIGHT = 11, CHASSIS_HEIGHT = 6;
    private static final double ROLL_DECELERATION = 14, MIN_REBOUND_SPEED = 9;

    static double radius(int kind) { return kind == World.POLLEN ? 1.4 : 1.8; }
    static double mass(int kind) { return kind == World.POLLEN ? .055 : .091; }

    static boolean advance(World.Ball b, Pose robot, Velocity velocity) {
        return advance(b, robot, velocity, ChassisProfile.STANDARD);
    }
    static boolean advance(World.Ball b, Pose robot, Velocity velocity, ChassisProfile chassis) {
        advanceFloor(b, World.STEP);
        if (b.z >= WALL_HEIGHT && (b.x < 0 || b.x > Field.SIZE || b.y < 0 || b.y > Field.SIZE)) return false;
        if (b.z < WALL_HEIGHT) boards(b);
        if (b.z < CHASSIS_HEIGHT) {
            robotContact(b, robot, velocity, chassis);
            for (double[] flower : Field.FLOWERS) column(b, flower[0], flower[1], 2.65);
            for (double x : new double[]{Field.FRAME.getMinX(), Field.FRAME.getMaxX()}) {
                column(b, x, Field.FRAME.getMinY(), 1.15);
                column(b, x, Field.FRAME.getMaxY(), 1.15);
            }
            boards(b);
        }
        return true;
    }

    private static void advanceFloor(World.Ball ball, double seconds) {
        if (ball.z <= 0 && ball.vz <= 0) {
            double speed = Math.hypot(ball.vx, ball.vy);
            if (speed == 0) return;
            double movingTime = Math.min(seconds, speed / ROLL_DECELERATION);
            double fraction = ROLL_DECELERATION * movingTime / speed;
            ball.x += ball.vx * movingTime * (1 - fraction / 2);
            ball.y += ball.vy * movingTime * (1 - fraction / 2);
            ball.vx *= 1 - fraction;
            ball.vy *= 1 - fraction;
            return;
        }
        double floorTime = (ball.vz + Math.sqrt(ball.vz * ball.vz + 2 * GRAVITY * ball.z)) / GRAVITY;
        double flight = Math.min(seconds, floorTime);
        ball.x += ball.vx * flight;
        ball.y += ball.vy * flight;
        ball.z += (ball.vz - GRAVITY * flight / 2) * flight;
        ball.vz -= GRAVITY * flight;
        if (floorTime > seconds) return;

        ball.z = 0;
        ball.vz *= -FLOOR_BOUNCE;
        if (ball.vz < MIN_REBOUND_SPEED) ball.vz = 0;
        ball.vx *= .8;
        ball.vy *= .8;
        if (seconds > flight) advanceFloor(ball, seconds - flight);
    }

    private static void boards(World.Ball b) {
        double radius = radius(b.kind);
        double aboveEdge = Math.max(0, b.z + radius - WALL_HEIGHT);
        if (aboveEdge >= radius) return;
        double r = Math.sqrt(radius * radius - aboveEdge * aboveEdge), max = Field.SIZE - r;
        if (b.x < r) { b.x = r; b.vx = Math.max(0, -b.vx * BOARD_BOUNCE); }
        if (b.x > max) { b.x = max; b.vx = Math.min(0, -b.vx * BOARD_BOUNCE); }
        if (b.y < r) { b.y = r; b.vy = Math.max(0, -b.vy * BOARD_BOUNCE); }
        if (b.y > max) { b.y = max; b.vy = Math.min(0, -b.vy * BOARD_BOUNCE); }
    }

    private static void column(World.Ball b, double x, double y, double columnRadius) {
        double dx = b.x - x, dy = b.y - y;
        double limit = columnRadius + radius(b.kind);
        if (dx * dx + dy * dy >= limit * limit) return;
        double distance = Math.hypot(dx, dy);
        double nx = distance > 1e-8 ? dx / distance : 1;
        double ny = distance > 1e-8 ? dy / distance : 0;
        separate(b, nx, ny, limit - distance, 0, 0);
    }

    private static void robotContact(World.Ball b, Pose robot, Velocity velocity, ChassisProfile chassis) {
        double dx = b.x - robot.x(), dy = b.y - robot.y(), r = radius(b.kind);
        double halfLength = chassis.halfLength(), halfWidth = chassis.halfWidth();
        double bound = Math.hypot(halfLength, halfWidth) + r;
        if (Math.abs(dx) > bound || Math.abs(dy) > bound) return;
        double cos = Math.cos(robot.heading()), sin = Math.sin(robot.heading());
        double forward = dx * cos + dy * sin, left = -dx * sin + dy * cos;
        double df = forward - World.clamp(forward, -halfLength, halfLength);
        double dl = left - World.clamp(left, -halfWidth, halfWidth);
        double distance = Math.hypot(df, dl);
        if (distance >= r) return;
        double nx, ny, overlap;
        if (distance > 1e-8) {
            nx = df / distance;
            ny = dl / distance;
            overlap = r - distance;
        } else if (halfLength - Math.abs(forward) < halfWidth - Math.abs(left)) {
            nx = Math.copySign(1, forward);
            ny = 0;
            overlap = r + halfLength - Math.abs(forward);
        } else {
            nx = 0;
            ny = Math.copySign(1, left);
            overlap = r + halfWidth - Math.abs(left);
        }
        separate(b, nx * cos - ny * sin, nx * sin + ny * cos, overlap,
                velocity.vx - velocity.omega * dy, velocity.vy + velocity.omega * dx);
    }

    private static void separate(World.Ball b, double nx, double ny, double overlap, double surfaceX, double surfaceY) {
        b.x += overlap * nx;
        b.y += overlap * ny;
        double approach = (b.vx - surfaceX) * nx + (b.vy - surfaceY) * ny;
        if (approach < 0) {
            b.vx -= 1.38 * approach * nx;
            b.vy -= 1.38 * approach * ny;
        }
    }

    static void resolvePairs(List<World.Ball> pieces) {
        for (int i = 0; i < pieces.size(); i++) {
            World.Ball a = pieces.get(i);
            for (int j = i + 1; j < pieces.size(); j++) resolve(a, pieces.get(j));
        }
        for (World.Ball ball : pieces) if (ball.z < WALL_HEIGHT) boards(ball);
    }

    static void resolve(World.Ball a, World.Ball b) {
        double ra = radius(a.kind), rb = radius(b.kind), max = ra + rb;
        double dx = b.x - a.x, dy = b.y - a.y, dz = b.z + rb - a.z - ra;
        double square = dx * dx + dy * dy + dz * dz;
        if (square >= max * max) return;
        if (a.z == 0 && b.z == 0) {
            max = Math.sqrt(max * max - dz * dz);
            square = dx * dx + dy * dy;
            dz = 0;
        }
        double distance = Math.sqrt(square);
        double nx = distance > 1e-8 ? dx / distance : 1;
        double ny = distance > 1e-8 ? dy / distance : 0;
        double nz = distance > 1e-8 ? dz / distance : 0;
        double aInv = 1 / mass(a.kind), bInv = 1 / mass(b.kind);
        double correction = (max - distance) / (aInv + bInv);
        a.x -= correction * aInv * nx; a.y -= correction * aInv * ny;
        b.x += correction * bInv * nx; b.y += correction * bInv * ny;
        a.z = Math.max(0, a.z - correction * aInv * nz);
        b.z = Math.max(0, b.z + correction * bInv * nz);
        double approach = (b.vx - a.vx) * nx + (b.vy - a.vy) * ny + (b.vz - a.vz) * nz;
        if (approach >= 0) return;
        double impulse = -1.42 * approach / (aInv + bInv);
        a.vx -= impulse * aInv * nx; a.vy -= impulse * aInv * ny; a.vz -= impulse * aInv * nz;
        b.vx += impulse * bInv * nx; b.vy += impulse * bInv * ny; b.vz += impulse * bInv * nz;
    }
}
