package ducksim;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import java.awt.Shape;
import java.awt.geom.*;
import java.util.*;

final class World {
    static final double STEP = .005, HALF = 8.5, FORWARD_SPEED = 58, STRAFE_SPEED = 48;
    static final double INTAKE_RADIUS = 1.25;
    private static final double INTAKE_REACH = 3.5, INTAKE_MAX_BOTTOM_HEIGHT = 1.45;
    private static final double RAMP_TRAVEL_SECONDS = .38, FLOWER_ALIGNMENT = 3;
    static final double TURRET_MUZZLE = 7.5, TURRET_HEIGHT = 16;
    private static final double TURRET_RATE = Math.toRadians(240), SHOT_HORIZONTAL = 83.6, SHOT_VERTICAL = 191.4;
    static final double HIVE_TIP_SECONDS = .45;
    static final int POLLEN = -1;
    static final int MAX_CONTROLLED = 4;
    record Piece(int kind, double x, double y, double z) {}
    static final class Ball {
        final int kind;
        final boolean humanPlayerNectar;
        double x, y, z, vx, vy, vz;
        Ball(int kind, double x, double y, double z) {
            this(kind, x, y, z, false);
        }
        Ball(int kind, double x, double y, double z, boolean humanPlayerNectar) {
            this.kind = kind;
            this.humanPlayerNectar = humanPlayerNectar;
            this.x = x;
            this.y = y;
            this.z = z;
        }
    }

    final Mode mode;
    final int side;
    final Robot robot;
    final double nominalLoop, jitter;
    final double simulatedLatencyMs;
    final Random random = new Random(739);
    final ArrayDeque<Integer> inventory = new ArrayDeque<>();
    final List<Deque<Integer>> flowers = new ArrayList<>();
    final List<Deque<Integer>> cells = new ArrayList<>();
    final List<Ball> balls = new ArrayList<>();
    final int[] released = new int[2], tips = new int[2], autoPoints = new int[2];
    final double[] lastTipAt = {-1, -1};
    private static final class SpillingPiece {
        final int cell;
        final double tippedAt, lift;
        final Ball ball;
        double depth, outwardSpeed;

        SpillingPiece(int cell, double tippedAt, Ball local) {
            this.cell = cell;
            this.tippedAt = tippedAt;
            depth = local.y;
            lift = local.z + PiecePhysics.radius(local.kind);
            HiveCell rim = HiveCell.at(cell, 1);
            ball = new Ball(local.kind, rim.x() + local.x, rim.yAt(lift, depth),
                    rim.zAt(lift, depth) - PiecePhysics.radius(local.kind));
        }
    }
    private final List<SpillingPiece> spillingPieces = new ArrayList<>();
    private final List<HiveInterior> hiveInteriors = List.of(new HiveInterior(), new HiveInterior(),
            new HiveInterior(), new HiveInterior());
    final double[][] encoder = new double[2][4];
    final double[] motors = new double[4], auxiliary = new double[4], wheelSpeed = new double[4];
    final Map<String, String> telemetry = new LinkedHashMap<>();
    final Deque<Pose> trail = new ArrayDeque<>();
    List<Pose> route = List.of();
    Pose pose;
    Velocity velocity = Velocity.zero();
    Phase phase;
    double elapsed, phaseStarted, ioTime, loopSeconds, nextLoop, callbackMs, lastLoop;
    double lastPickup = -1, lastAction = -1;
    static final double LIFT_HOME = 4, LIFT_RELEASE = Field.FLOWER_OPENING + 2, LIFT_RATE = 32;
    double flowerLift = LIFT_HOME;
    ChassisProfile chassis = ChassisProfile.STANDARD;
    double rampProgress;
    boolean lowerRamp, floorNectarIntake = true, humanPlayerNectarIntake;
    private boolean tilePollenStaged;
    private double lastFeed = -1;
    double turretYaw, turretTarget, forwardSpeed = FORWARD_SPEED, strafeSpeed = STRAFE_SPEED;
    private double flowerRequestUntil = -1;
    int frame, impacts;
    boolean started, chassisContact;
    long controlLoops;
    Controls controls = Controls.NONE;

    World(Mode mode, int side, double nominalMs, double jitterMs, double latencyMs) {
        this.mode = mode;
        this.side = side;
        nominalLoop = nominalMs / 1000;
        jitter = jitterMs / 1000;
        simulatedLatencyMs = latencyMs;
        loopSeconds = nominalLoop;
        phase = mode == Mode.TELEOP ? Phase.TELEOP : Phase.AUTO;
        pose = side == 0 ? new Pose(HALF, 70, 0) : new Pose(144 - HALF, 74, Math.PI);
        for (int i = 0; i < 4; i++) {
            var flower = new ArrayDeque<Integer>();
            for (int j = 0; j < 4; j++) flower.add(POLLEN);
            flowers.add(flower);
            cells.add(new ArrayDeque<>());
            inventory.add(POLLEN);
            add(POLLEN, 2 + i * 5, 2);
            add(POLLEN, 142 - i * 5, 142);
        }
        for (int s = 0; s < 2; s++) {
            // The other robots' preloads are held by those robots, outside the single-robot model.
            for (int i = 0; i < 3; i++) activeCell(s).add(s);
        }
        robot = new Robot(this, latencyMs / 1000);
        trail.add(pose);
    }

    void init(Program program) { program.init(robot); }
    void stageTileLinePollen() {
        if (started || elapsed != 0 || tilePollenStaged) return;
        tilePollenStaged = true;
        double x = side == 0 ? Field.TILE : Field.SIZE - Field.TILE;
        double radius = PiecePhysics.radius(POLLEN);
        for (int i = 0; i < MAX_CONTROLLED; i++) {
            double offset = radius + i * 2.9;
            double y = side == 0 ? Field.SIZE - offset : offset;
            add(POLLEN, x, y);
        }
    }
    void step(Program program, Controls input) {
        if (phase == Phase.FINISHED) return;
        controls = phase == Phase.TELEOP ? input : Controls.NONE;
        if (phase != Phase.TRANSITION && elapsed + 1e-9 >= nextLoop) {
            ioTime = 0;
            robot.controlHub.beginLoop();
            robot.expansionHub.beginLoop();
            long start = System.nanoTime();
            if (!started) {
                program.start(robot);
                started = true;
            }
            loopSeconds = elapsed == phaseStarted ? nominalLoop : elapsed - lastLoop;
            lastLoop = elapsed;
            program.loop(robot);
            if (!robot.follower().idle()) robot.follower().update(loopSeconds);
            callbackMs = (System.nanoTime() - start) / 1e6;
            controlLoops++;
            double period = Math.max(STEP, nominalLoop + (2 * random.nextDouble() - 1) * jitter);
            // Carry the fractional deadline. Desktop callback time is telemetry, not hub time.
            nextLoop = Math.max(nextLoop + period, elapsed + ioTime);
        }
        elapsed += STEP;
        robot.controlHub.advance();
        robot.expansionHub.advance();
        move();
        updateRamp();
        double yawError = Math.IEEEremainder(turretTarget - turretYaw, 2 * Math.PI);
        turretYaw = Math.IEEEremainder(turretYaw + clamp(yawError, -TURRET_RATE * STEP, TURRET_RATE * STEP), 2 * Math.PI);
        updateFlowerLift();
        if (auxiliary[0] > .5) pickup();
        updateBalls();
        if (++frame % 8 == 0 && trail.getLast().distance(pose) > .3) {
            if (trail.size() == 750) trail.removeFirst();
            trail.addLast(pose);
        }
        double duration = phase == Phase.AUTO ? 30 : phase == Phase.TRANSITION ? 8 : 120;
        if (elapsed - phaseStarted + 1e-8 >= duration) endPhase(program);
    }

    private void endPhase(Program program) {
        if (started) program.stop(robot);
        started = false;
        robot.follower().stop();
        robot.controlHub.stop();
        robot.expansionHub.stop();
        flowerRequestUntil = -1;
        if (phase == Phase.AUTO) {
            if (inside()) autoPoints[side] += 3;
            if (parked()) autoPoints[side] += 5;
        }
        phase = switch (phase) {
            case AUTO -> mode == Mode.MATCH ? Phase.TRANSITION : Phase.FINISHED;
            case TRANSITION -> Phase.TELEOP;
            default -> Phase.FINISHED;
        };
        phaseStarted = elapsed;
        nextLoop = elapsed;
    }

    private boolean inside() {
        Rectangle2D box = chassisFootprint(pose).getBounds2D();
        return box.getMinX() > .1 && box.getMinY() > .1 && box.getMaxX() < 143.9 && box.getMaxY() < 143.9;
    }
    boolean parked() { return chassisFootprint(pose).intersects(Field.loading(side)); }
    void apply(boolean expansion, double[] powers) {
        System.arraycopy(powers, 0, expansion ? auxiliary : motors, 0, 4);
    }
    Hub.Bulk sample(boolean expansion) {
        double[] values = encoder[expansion ? 1 : 0];
        double load = Arrays.stream(motors).map(Math::abs).average().orElse(0);
        return new Hub.Bulk((int) values[0], (int) values[1], (int) values[2], (int) values[3],
                pose, 12.7 - 1.15 * load, elapsed);
    }
    void telemetry(String key, Object value) {
        if (telemetry.size() >= 12 && !telemetry.containsKey(key)) return;
        telemetry.put(limit(key, 48), limit(String.valueOf(value), 100));
    }
    static String limit(String s, int max) { return s.substring(0, Math.min(s.length(), max)); }
    void setPose(Pose next) {
        if (!valid(next)) throw new IllegalArgumentException("Robot pose intersects a field obstacle or wall");
        pose = next;
        velocity = Velocity.zero();
        Arrays.fill(wheelSpeed, 0);
        trail.clear();
        trail.add(pose);
    }
    void setChassis(ChassisProfile profile) {
        var previous = chassis;
        chassis = java.util.Objects.requireNonNull(profile);
        if (!valid(pose)) {
            chassis = previous;
            throw new IllegalArgumentException("The new chassis does not fit at the current pose.");
        }
    }
    private Shape chassisFootprint(Pose p) {
        return rectangle(p, -chassis.halfLength(), -chassis.halfWidth(), chassis.length(), chassis.width());
    }
    private static Shape rectangle(Pose p, double x, double y, double w, double h) {
        var transform = AffineTransform.getTranslateInstance(p.x(), p.y());
        transform.rotate(p.heading());
        return transform.createTransformedShape(Field.rect(x, y, w, h));
    }
    private boolean valid(Pose p) {
        if (!Double.isFinite(p.x() + p.y() + p.heading())) return false;
        return fitsField(chassisFootprint(p)) && rampFits(p, rampProgress);
    }
    private boolean rampFits(Pose p, double progress) {
        if (progress <= 0) return true;
        return fitsField(rectangle(p, chassis.halfLength(), -chassis.rampWidth() / 2,
                (chassis.loweredReach() - chassis.halfLength()) * progress, chassis.rampWidth()));
    }
    private static boolean fitsField(Shape shape) {
        Rectangle2D box = shape.getBounds2D();
        if (box.getMinX() < -1e-7 || box.getMinY() < -1e-7 ||
                box.getMaxX() > 144.0000001 || box.getMaxY() > 144.0000001 ||
                shape.intersects(Field.FRAME)) return false;
        for (double[] flower : Field.FLOWERS) {
            if (shape.intersects(Field.rect(flower[0] - 2.5, flower[1] - 2.5, 5, 5))) return false;
        }
        return true;
    }
    private void move() {
        for (int i = 0; i < 4; i++) {
            double tau = Math.abs(motors[i]) > .001 ? .13 : robot.pedro.brake ? .065 : .33;
            wheelSpeed[i] += (motors[i] - wheelSpeed[i]) * (1 - Math.exp(-STEP / tau));
            encoder[0][i] += wheelSpeed[i] * 2200 * STEP;
            encoder[1][i] += auxiliary[i] * 1400 * STEP;
        }
        double f = (wheelSpeed[0] + wheelSpeed[1] + wheelSpeed[2] + wheelSpeed[3]) * forwardSpeed / 4;
        double s = (-wheelSpeed[0] + wheelSpeed[1] + wheelSpeed[2] - wheelSpeed[3]) * strafeSpeed / 4;
        double turn = (-wheelSpeed[0] + wheelSpeed[1] - wheelSpeed[2] + wheelSpeed[3]) * 3.8 / 4;
        Pose old = pose;
        double midpointHeading = pose.heading() + turn * STEP / 2;
        double cos = Math.cos(midpointHeading), sin = Math.sin(midpointHeading);
        double vx = f * cos - s * sin, vy = f * sin + s * cos;
        var next = new Pose(old.x() + vx * STEP, old.y() + vy * STEP, old.heading() + turn * STEP);
        if (valid(next)) {
            pose = next;
            chassisContact = false;
        }
        else {
            // Advance to the contact before trying the unused tangential travel.
            double safe = 0, blocked = 1;
            for (int i = 0; i < 9; i++) {
                double progress = (safe + blocked) / 2;
                var candidate = new Pose(old.x() + vx * STEP * progress,
                        old.y() + vy * STEP * progress, old.heading() + turn * STEP * progress);
                if (valid(candidate)) {
                    safe = progress;
                    pose = candidate;
                } else blocked = progress;
            }
            var alongX = new Pose(next.x(), pose.y(), pose.heading());
            var alongY = new Pose(pose.x(), next.y(), pose.heading());
            boolean clearsX = valid(alongX), clearsY = valid(alongY);
            if (clearsX && (!clearsY || Math.abs(vx) >= Math.abs(vy))) pose = alongX;
            else if (clearsY) pose = alongY;
            var turning = new Pose(pose.x(), pose.y(), next.heading());
            if (valid(turning)) pose = turning;
            if (!chassisContact) impacts++;
            chassisContact = true;
        }
        velocity = new Velocity((pose.x() - old.x()) / STEP, (pose.y() - old.y()) / STEP,
                Math.IEEEremainder(pose.heading() - old.heading(), 2 * Math.PI) / STEP);
    }
    private void updateRamp() {
        double next = clamp(rampProgress + (lowerRamp ? 1 : -1) * STEP / RAMP_TRAVEL_SECONDS, 0, 1);
        if (next <= rampProgress || rampFits(pose, next)) rampProgress = next;
    }
    private double frontX() { return pose.x() + chassis.intakeAxle() * Math.cos(pose.heading()); }
    private double frontY() { return pose.y() + chassis.intakeAxle() * Math.sin(pose.heading()); }
    private double intakeDistance(double x, double y, double radius) {
        double dx = x - pose.x(), dy = y - pose.y();
        double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
        double forward = dx * cos + dy * sin, lateral = -dx * sin + dy * cos;
        if (forward < chassis.halfLength() - .6 || Math.abs(lateral) > chassis.halfWidth() + radius) return Double.POSITIVE_INFINITY;
        double fromRoller = Math.abs(forward - chassis.intakeAxle());
        return fromRoller <= INTAKE_REACH + radius ? fromRoller : Double.POSITIVE_INFINITY;
    }
    private boolean running() { return phase == Phase.AUTO || phase == Phase.TELEOP; }
    private void pickup() {
        if (!running()) return;
        boolean canCollect = inventory.size() < MAX_CONTROLLED && elapsed - lastPickup >= .27;
        Ball target = null;
        double nearest = Double.POSITIVE_INFINITY;
        for (Ball ball : balls) {
            if (ball.z > INTAKE_MAX_BOTTOM_HEIGHT) continue;
            double radius = PiecePhysics.radius(ball.kind);
            double distance = intakeDistance(ball.x, ball.y, radius);
            boolean offeredNectar = humanPlayerNectarIntake && ball.kind == side && ball.humanPlayerNectar;
            if (ball.kind != POLLEN && !floorNectarIntake && !offeredNectar) {
                if (distance <= INTAKE_RADIUS + radius) repelNectar(ball);
            } else if (canCollect && distance < nearest) {
                target = ball;
                nearest = distance;
            }
        }
        if (!canCollect) return;
        if (target != null) {
            inventory.add(target.kind);
            balls.remove(target);
            lastPickup = elapsed;
            return;
        }
        for (int i = 0; i < 4; i++) {
            var p = Field.FLOWERS[i];
            var stack = flowers.get(i);
            if (Objects.equals(stack.peekFirst(), POLLEN) && flowerIntakeAligned(p)) {
                inventory.add(stack.removeFirst());
                lastPickup = elapsed;
                return;
            }
        }
    }
    private void repelNectar(Ball ball) {
        double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
        double relativeSpeed = (ball.vx - velocity.vx) * cos + (ball.vy - velocity.vy) * sin;
        double push = Math.max(0, 16 - relativeSpeed);
        ball.vx += push * cos;
        ball.vy += push * sin;
    }
    private boolean flowerIntakeAligned(double[] center) {
        if (rampProgress < .99) return false;
        double dx = center[0] - pose.x(), dy = center[1] - pose.y();
        double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
        double forward = dx * cos + dy * sin;
        return forward >= chassis.loweredReach() && forward <= chassis.loweredReach() + 5
                && Math.abs(-dx * sin + dy * cos) <= FLOWER_ALIGNMENT;
    }
    private boolean canUse() { return running() && !inventory.isEmpty() && elapsed - lastAction >= .26; }
    boolean launch(double power) {
        if (!canUse() || !(power > 0)) return false;
        double aim = turretYaw + pose.heading(), speed = clamp(power, .32, 1);
        double cos = Math.cos(aim), sin = Math.sin(aim);
        var ball = new Ball(inventory.removeFirst(), pose.x() + TURRET_MUZZLE * cos,
                pose.y() + TURRET_MUZZLE * sin, TURRET_HEIGHT);
        ball.vx = cos * SHOT_HORIZONTAL * speed + velocity.vx;
        ball.vy = sin * SHOT_HORIZONTAL * speed + velocity.vy;
        ball.vz = SHOT_VERTICAL * speed;
        balls.add(ball);
        lastAction = elapsed;
        return true;
    }
    private record HiveShot(double yaw, double power) {}
    private HiveShot aimSolution() {
        HiveCell cell = HiveCell.at(side * 2 + tips[side] % 2, 1);
        double lift = HiveCell.HEIGHT * .43;
        double dx = cell.x() - pose.x(), dy = cell.yAt(lift, 0) - pose.y();
        double radius = PiecePhysics.radius(inventory.isEmpty() ? POLLEN : inventory.getFirst());
        double dz = cell.zAt(lift, 0) - radius - TURRET_HEIGHT;
        double lo = .02, hi = 1.35;
        if (shotHeightError(dx, dy, dz, lo) < 0 || shotHeightError(dx, dy, dz, hi) > 0) return null;
        for (int i = 0; i < 22; i++) {
            double t = (lo + hi) / 2;
            if (shotHeightError(dx, dy, dz, t) > 0) lo = t;
            else hi = t;
        }
        double t = (lo + hi) / 2;
        double x = dx - velocity.vx * t, y = dy - velocity.vy * t;
        double distance = Math.hypot(x, y);
        double power = (distance - TURRET_MUZZLE) / (SHOT_HORIZONTAL * t);
        if (!(power >= .32 && power <= 1)) return null;
        double heading = Math.atan2(y, x);
        double normalSpeed = (dy - TURRET_MUZZLE * Math.sin(heading)) / t * cell.normalY()
                + (SHOT_VERTICAL * power - PiecePhysics.GRAVITY * t) * cell.normalZ();
        if (normalSpeed >= 0 || cell.signedDistance(pose.y() + TURRET_MUZZLE * Math.sin(heading),
                TURRET_HEIGHT + radius) <= 0) return null;
        return new HiveShot(Math.IEEEremainder(heading - pose.heading(), 2 * Math.PI), power);
    }
    private double shotHeightError(double dx, double dy, double dz, double t) {
        double range = Math.hypot(dx - velocity.vx * t, dy - velocity.vy * t) - TURRET_MUZZLE;
        return SHOT_VERTICAL / SHOT_HORIZONTAL * range - .5 * PiecePhysics.GRAVITY * t * t - dz;
    }
    void aimTurretAtHive() {
        HiveShot solution = aimSolution();
        if (solution != null) turretTarget = solution.yaw;
        else {
            HiveCell cell = HiveCell.at(side * 2 + tips[side] % 2, 1);
            turretTarget = Math.IEEEremainder(Math.atan2(cell.yAt(HiveCell.HEIGHT * .43, 0) - pose.y(),
                    cell.x() - pose.x()) - pose.heading(), 2 * Math.PI);
        }
    }
    boolean launchAtHive() {
        if (!canUse() || hiveRotating(side)) return false;
        HiveShot solution = aimSolution();
        if (solution == null) {
            if (controls.launch()) telemetry("Shot", "Move to line up with the raised hive");
            return false;
        }
        turretTarget = solution.yaw;
        if (Math.abs(Math.IEEEremainder(turretTarget - turretYaw, 2 * Math.PI)) > Math.toRadians(1.4)) {
            if (controls.launch()) telemetry("Shot", "Turret aligning");
            return false;
        }
        boolean fired = launch(solution.power);
        if (fired && controls.launch()) telemetry("Shot", "Fired");
        return fired;
    }
    void place() {
        if (!canUse() || phase != Phase.TELEOP || elapsed - phaseStarted < 60) return;
        flowerRequestUntil = elapsed + .10;
    }
    private void updateFlowerLift() {
        boolean requested = phase == Phase.TELEOP && elapsed <= flowerRequestUntil;
        double target = requested ? LIFT_RELEASE : LIFT_HOME;
        flowerLift += clamp(target - flowerLift, -LIFT_RATE * STEP, LIFT_RATE * STEP);
        if (!requested || flowerLift < LIFT_RELEASE - .001 || !canUse() || velocity.linSpeed() > 5) return;
        double releaseX = pose.x() + 11.4 * Math.cos(pose.heading());
        double releaseY = pose.y() + 11.4 * Math.sin(pose.heading());
        for (int i = 0; i < 4; i++) {
            var p = Field.FLOWERS[i];
            if (fitsFlower(inventory.getFirst(), releaseX, releaseY, p) && flowerHasRoom(i)) {
                var piece = new Ball(inventory.removeFirst(), releaseX, releaseY, flowerLift);
                balls.add(piece);
                lastAction = elapsed;
                return;
            }
        }
    }
    void drop() {
        if (canUse()) {
            add(inventory.removeFirst(), frontX(), frontY());
            lastAction = elapsed;
        }
    }
    void feed() {
        if (phase != Phase.TELEOP || elapsed - lastFeed < .35) return;
        if (released[side] >= 5) {
            telemetry("Human player", "All five nectar released");
            return;
        }
        boolean late = elapsed - phaseStarted >= 60;
        if (!late && released[side] >= tips[side]) {
            telemetry("Human player", "Next hive tip or final minute unlocks nectar");
            return;
        }
        var zone = Field.loading(side);
        double radius = PiecePhysics.radius(side);
        double x = side == 0 ? zone.getMinX() + radius + .4 : zone.getMaxX() - radius - .4;
        Shape body = chassisFootprint(pose);
        for (int slot = 0; slot < 5; slot++) {
            double y = zone.getMinY() + radius + .6 + slot * 4;
            if (body.intersects(x - radius, y - radius, radius * 2, radius * 2)
                    || balls.stream().anyMatch(b -> b.z < radius && Math.hypot(b.x - x, b.y - y)
                            < radius + PiecePhysics.radius(b.kind) + .15)) continue;
            balls.add(new Ball(side, x, y, 0, true));
            released[side]++;
            lastFeed = elapsed;
            telemetry("Human player", inventory.size() >= MAX_CONTROLLED
                    ? "Nectar on the loading tile. Magazine full." : "Nectar on the loading tile");
            return;
        }
        telemetry("Human player", "Clear space on the loading tile");
    }
    private Deque<Integer> activeCell(int s) { return cells.get(s * 2 + tips[s] % 2); }
    private void add(int kind, double x, double y) {
        double r = PiecePhysics.radius(kind);
        balls.add(new Ball(kind, clamp(x, r, Field.SIZE - r), clamp(y, r, Field.SIZE - r), 0));
    }
    private static boolean fitsFlower(int kind, double x, double y, double[] center) {
        return Math.hypot(x - center[0], y - center[1]) <= 2 - PiecePhysics.radius(kind) + .0001;
    }
    private boolean flowerHasRoom(int flower) {
        double topOfStack = Field.FLOWER_BASE + flowers.get(flower).stream()
                .mapToDouble(kind -> 2 * PiecePhysics.radius(kind)).sum();
        return topOfStack < Field.FLOWER_OPENING;
    }
    private void updateBalls() {
        updateHiveInteriors();
        spillTippedHives();
        var iterator = balls.iterator();
        while (iterator.hasNext()) {
            Ball ball = iterator.next();
            double oldX = ball.x, oldY = ball.y, oldHeight = ball.z;
            if (!PiecePhysics.advance(ball, pose, velocity, chassis)) {
                iterator.remove();
                continue;
            }
            boolean placed = false;
            if (oldHeight >= Field.FLOWER_OPENING && ball.z < Field.FLOWER_OPENING && ball.vz < 0) {
                for (int f = 0; f < Field.FLOWERS.length; f++) {
                    double[] flower = Field.FLOWERS[f];
                    if (fitsFlower(ball.kind, ball.x, ball.y, flower)
                            && flowerHasRoom(f) && phase == Phase.TELEOP && elapsed - phaseStarted >= 60) {
                        iterator.remove();
                        flowers.get(f).addLast(ball.kind);
                        placed = true;
                        break;
                    }
                }
            }
            if (!placed && Math.max(oldHeight, ball.z) >= HiveCell.LOW_LIP_HEIGHT - 3
                    && enterHive(ball, oldX, oldY, oldHeight)) {
                iterator.remove();
            }
        }
        PiecePhysics.resolvePairs(balls);
    }
    private boolean enterHive(Ball ball, double oldX, double oldY, double oldHeight) {
        double radius = PiecePhysics.radius(ball.kind);
        for (int s = 0; s < 2; s++) {
            if (hiveRotating(s)) continue;
            int index = s * 2 + tips[s] % 2;
            HiveCell opening = HiveCell.at(index, 1);
            double before = opening.signedDistance(oldY, oldHeight + radius);
            double after = opening.signedDistance(ball.y, ball.z + radius);
            if (!(before > 0 && after <= 0)) continue;
            double t = before / (before - after);
            double x = oldX + t * (ball.x - oldX);
            double y = oldY + t * (ball.y - oldY);
            double z = oldHeight + radius + t * (ball.z - oldHeight);
            double h = opening.heightInOpening(y, z);
            double sideOffset = Math.abs(x - opening.x());
            if (sideOffset <= HiveCell.WIDTH / 2 - radius && h >= radius && h <= HiveCell.HEIGHT - radius) {
                double sine = Math.sin(opening.tilt()), cosine = Math.cos(opening.tilt());
                Ball local = new Ball(ball.kind, x - opening.x(), radius, h - radius);
                local.vx = ball.vx;
                local.vy = -(ball.vy * opening.normalY() + ball.vz * sine);
                local.vz = -opening.direction() * sine * ball.vy + cosine * ball.vz;
                hiveInteriors.get(index).enter(local, elapsed);
                return true;
            }
            if (sideOffset <= HiveCell.WIDTH / 2 + radius && h >= -radius && h <= HiveCell.HEIGHT + radius) {
                double normalSpeed = ball.vy * opening.normalY() + ball.vz * opening.normalZ();
                ball.x = x;
                ball.y = y + radius * opening.normalY();
                ball.z = z - radius + radius * opening.normalZ();
                ball.vy -= 1.4 * normalSpeed * opening.normalY();
                ball.vz -= 1.4 * normalSpeed * opening.normalZ();
            }
        }
        return false;
    }
    private boolean hiveRotating(int alliance) {
        return tips[alliance] > 0 && elapsed - lastTipAt[alliance] < HIVE_TIP_SECONDS;
    }

    private void updateHiveInteriors() {
        for (int s = 0; s < 2; s++) {
            if (hiveRotating(s)) continue;
            int index = s * 2 + tips[s] % 2;
            var cell = cells.get(index);
            HiveInterior interior = hiveInteriors.get(index);
            interior.advance(cell, elapsed);
            if (cell.stream().mapToDouble(PiecePhysics::mass).sum() < .438 - 1e-9) continue;
            tips[s]++;
            lastTipAt[s] = elapsed;
            for (Ball local : interior.contents(cell)) {
                spillingPieces.add(new SpillingPiece(index, elapsed, local));
            }
            interior.clear();
            cell.clear();
        }
    }

    private void spillTippedHives() {
        var pieces = spillingPieces.iterator();
        while (pieces.hasNext()) {
            SpillingPiece piece = pieces.next();
            double sinceTip = elapsed - piece.tippedAt;
            HiveCell rim = HiveCell.at(piece.cell, HiveCell.raisedFraction(false, sinceTip));
            // Gravity rolls each piece down the rotating cell floor and out over the lip.
            double acceleration = -Math.sin(rim.tilt()) * PiecePhysics.GRAVITY * 5 / 7;
            double speed = Math.max(0, piece.outwardSpeed + acceleration * STEP);
            piece.depth -= (piece.outwardSpeed + speed) * STEP / 2;
            piece.outwardSpeed = speed;
            double depth = Math.max(0, piece.depth);
            piece.ball.y = rim.yAt(piece.lift, depth);
            piece.ball.z = rim.zAt(piece.lift, depth) - PiecePhysics.radius(piece.ball.kind);
            if (piece.depth > 0) continue;

            HiveCell previous = HiveCell.at(piece.cell, HiveCell.raisedFraction(false, sinceTip - STEP));
            piece.ball.vy = (rim.yAt(piece.lift, 0) - previous.yAt(piece.lift, 0)) / STEP
                    + rim.normalY() * speed;
            piece.ball.vz = (rim.zAt(piece.lift, 0) - previous.zAt(piece.lift, 0)) / STEP
                    + rim.normalZ() * speed;
            balls.add(piece.ball);
            pieces.remove();
        }
    }

    List<Piece> visiblePieces() {
        var visible = new ArrayList<Piece>(balls.size() + spillingPieces.size());
        for (Ball ball : balls) visible.add(new Piece(ball.kind, ball.x, ball.y, ball.z));
        for (SpillingPiece piece : spillingPieces) {
            Ball ball = piece.ball;
            visible.add(new Piece(ball.kind, ball.x, ball.y, ball.z));
        }
        for (int index = 0; index < cells.size(); index++) {
            HiveCell rim = HiveCell.at(index, 1);
            for (Ball local : hiveInteriors.get(index).contents(cells.get(index))) {
                double radius = PiecePhysics.radius(local.kind), height = local.z + radius;
                visible.add(new Piece(local.kind, rim.x() + local.x, rim.yAt(height, local.y),
                        rim.zAt(height, local.y) - radius));
            }
        }
        return List.copyOf(visible);
    }
    int score(int s) {
        int score = autoPoints[s] + 20 * tips[s] + 2 * activeCell(s).size();
        for (Ball ball : balls) {
            if (ball.z == 0 && Field.garden(s).intersects(
                    ball.x - PiecePhysics.radius(ball.kind), ball.y - PiecePhysics.radius(ball.kind),
                    2 * PiecePhysics.radius(ball.kind), 2 * PiecePhysics.radius(ball.kind))) score++;
        }
        for (var flower : flowers) {
            var nectar = flower.stream().filter(k -> k != POLLEN).toList();
            if (!nectar.isEmpty()) {
                if (nectar.getFirst() == s) score += 5;
                if (nectar.getLast() == s) score += 2 * flower.size();
            }
        }
        if (s == side && mode != Mode.AUTO && parked() && (phase == Phase.TELEOP || phase == Phase.FINISHED)) score += 5;
        return score;
    }
    static double clamp(double value, double lo, double hi) {
        return Double.isFinite(value) ? Math.max(lo, Math.min(hi, value)) : 0;
    }
}
