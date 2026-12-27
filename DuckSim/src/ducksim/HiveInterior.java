package ducksim;

import java.util.ArrayList;
import java.util.Deque;
import java.util.List;

/** Sphere motion in the raised cell, in lateral, depth and floor-relative coordinates. */
final class HiveInterior {
    private static final double SETTLE_SECONDS = .22;
    private static final double WALL_BOUNCE = .48;
    private static final double FLOOR_BOUNCE = .34;

    private static final class Entry {
        final World.Ball ball;
        final double entered;
        boolean counted;

        Entry(World.Ball ball, double entered, boolean counted) {
            this.ball = ball;
            this.entered = entered;
            this.counted = counted;
        }
    }

    private final List<Entry> pieces = new ArrayList<>();
    private int counted;

    void enter(World.Ball ball, double elapsed) {
        pieces.add(new Entry(ball, elapsed, false));
    }

    void advance(Deque<Integer> cell, double elapsed) {
        sync(cell);
        double step = World.STEP;
        double floorGravity = Math.cos(HiveCell.TILT) * PiecePhysics.GRAVITY;
        double depthGravity = Math.sin(HiveCell.TILT) * PiecePhysics.GRAVITY;
        for (Entry entry : pieces) {
            World.Ball ball = entry.ball;
            boolean grounded = ball.z <= 0 && ball.vz <= 0;
            ball.vy += depthGravity * step;
            if (grounded) {
                ball.vx *= .94;
                ball.vy *= .94;
            } else ball.vz -= floorGravity * step;
            ball.x += ball.vx * step;
            ball.y += ball.vy * step;
            ball.z += ball.vz * step;
            contain(ball);
        }
        for (int i = 0; i < pieces.size(); i++) {
            World.Ball a = pieces.get(i).ball;
            for (int j = i + 1; j < pieces.size(); j++) {
                PiecePhysics.resolve(a, pieces.get(j).ball);
            }
        }
        for (Entry entry : pieces) {
            contain(entry.ball);
            if (!entry.counted && elapsed - entry.entered >= SETTLE_SECONDS) {
                cell.addLast(entry.ball.kind);
                entry.counted = true;
                counted++;
            }
        }
    }

    private static void contain(World.Ball ball) {
        double radius = PiecePhysics.radius(ball.kind);
        double side = HiveCell.WIDTH / 2 - radius;
        if (ball.x < -side || ball.x > side) {
            if (ball.x * ball.vx > 0) ball.vx *= -WALL_BOUNCE;
            ball.x = World.clamp(ball.x, -side, side);
        }
        if (ball.y < radius) {
            if (ball.vy < 0) ball.vy *= -WALL_BOUNCE;
            ball.y = radius;
        }
        if (ball.y > HiveCell.DEPTH - radius) {
            ball.vy = ball.vy > 2 ? -ball.vy * WALL_BOUNCE : Math.min(0, ball.vy);
            ball.y = HiveCell.DEPTH - radius;
        }
        if (ball.z > HiveCell.HEIGHT - 2 * radius) {
            if (ball.vz > 0) ball.vz *= -WALL_BOUNCE;
            ball.z = HiveCell.HEIGHT - 2 * radius;
        }
        if (ball.z <= 0 && ball.vz < 0) {
            ball.vz = ball.vz < -4 ? -ball.vz * FLOOR_BOUNCE : 0;
            ball.vx *= .83;
            ball.vy *= .83;
        }
        ball.z = Math.max(0, ball.z);
    }

    List<World.Ball> contents(Deque<Integer> cell) {
        sync(cell);
        return pieces.stream().map(entry -> entry.ball).toList();
    }

    void clear() {
        pieces.clear();
        counted = 0;
    }

    private void sync(Deque<Integer> cell) {
        if (counted == cell.size()) return;
        pieces.removeIf(entry -> entry.counted);
        int slot = 0;
        for (int kind : cell) {
            pieces.add(new Entry(new World.Ball(kind, HiveCell.storedOffset(slot), HiveCell.storedDepth(slot), 0),
                    0, true));
            slot++;
        }
        counted = slot;
    }
}
