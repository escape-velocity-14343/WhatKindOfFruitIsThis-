package ducksim;

import com.pedropathing.math.Pose;
import java.io.*;
import java.nio.file.*;
import java.awt.event.MouseEvent;
import java.awt.image.BufferedImage;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import javax.imageio.ImageIO;

public final class Smoke {
    private static final Program NOTHING = robot -> {};
    public static void main(String[] args) throws Exception {
        matchClock();
        hub();
        cadence();
        driving();
        mecanumProfile();
        piecePhysics();
        fullWidthIntake();
        teamIntakeRules();
        tileLinePollen();
        mechanics();
        hiveInteriorBounce();
        hiveSpill();
        humanPlayerTips();
        cadAndView();
        projectWorker();
        worker();
        System.out.println("DuckSim smoke checks passed.");
    }
    private static void matchClock() {
        var w = new World(Mode.MATCH, 0, 20, 0, 2);
        int[] starts = {0}, stops = {0};
        Program program = new Program() {
            @Override public void start(Robot robot) { starts[0]++; }
            @Override public void stop(Robot robot) { stops[0]++; }
            @Override public void loop(Robot robot) {}
        };
        tick(w, program, Controls.NONE, 6000);
        assert w.phase == Phase.TRANSITION : w.phase;
        tick(w, program, Controls.NONE, 1600);
        assert w.phase == Phase.TELEOP : w.phase;
        tick(w, program, Controls.NONE, 24000);
        assert w.phase == Phase.FINISHED : w.phase;
        assert starts[0] == 2 && stops[0] == 2;
        assert Math.abs(w.elapsed - 158) < 1e-6;
    }
    private static void hub() {
        var w = new World(Mode.TELEOP, 0, 20, 0, 8);
        var h = w.robot.controlHub;
        Program program = new Program() {
            public void start(Robot robot) { h.setCacheMode(Hub.Cache.MANUAL); h.setMotorPower(0, .75); }
            public void loop(Robot robot) {}
        };
        w.step(program, Controls.NONE);
        assert w.motors[0] == 0;
        w.step(program, Controls.NONE);
        assert w.motors[0] == .75;
        var initial = h.bulk();
        tick(w, program, Controls.NONE, 32);
        assert h.bulk().equals(initial);
        h.clearBulkCache();
        assert h.encoder(0) > initial.frontLeft();
        h.setCacheMode(Hub.Cache.OFF);
        double before = w.ioTime;
        h.encoder(0);
        h.encoder(1);
        assert Math.abs(w.ioTime - before - .016) < 1e-8;
        var latched = new World(Mode.TELEOP, 0, 20, 0, 8);
        var control = latched.robot.controlHub;
        var expansion = latched.robot.expansionHub;
        Program ordered = new Program() {
            @Override public void start(Robot robot) {
                control.setMotorPower(0, .4);
                control.encoder(0);
                control.encoder(1);
                assert Math.abs(latched.ioTime - .016) < 1e-8;
                expansion.encoder(0);
                control.encoder(0);
                assert Math.abs(latched.ioTime - .032) < 1e-8;
                expansion.setMotorPower(0, 1);
                control.setMotorPower(1, .6);
            }
            @Override public void loop(Robot robot) {}
        };
        tick(latched, ordered, Controls.NONE, 2);
        assert latched.motors[0] == .4 && latched.motors[1] == 0;
        assert latched.auxiliary[0] == 0;
        tick(latched, ordered, Controls.NONE, 6);
        assert latched.auxiliary[0] == 1 && latched.motors[1] == 0;
        tick(latched, ordered, Controls.NONE, 2);
        assert latched.motors[1] == .6;
    }
    private static void driving() {
        var w = new World(Mode.TELEOP, 0, 20, 0, 2);
        Program drive = robot -> robot.drive(robot.controls().forward(), robot.controls().left(), robot.controls().turn());
        var forward = new Controls(1, 0, 0, false, false, false, false, false);
        tick(w, drive, forward, 60);
        assert w.pose.x() > 17 : w.pose;
        assert Math.abs(w.pose.y() - 70) < .01;
        tick(w, drive, forward, 640);
        assert w.pose.x() <= Field.FRAME.getMinX() - World.HALF + .01 : w.pose;
        assert w.impacts > 0;
        tick(w, drive, Controls.NONE, 200);
        assert w.velocity.linSpeed() < .5 : w.velocity;
    }
    private static void cadence() {
        var w = new World(Mode.TELEOP, 0, 20, 2, 2);
        int[] calls = {0};
        tick(w, robot -> calls[0]++, Controls.NONE, 2000);
        assert calls[0] >= 493 && calls[0] <= 507 : calls[0];
        var replay = new World(Mode.TELEOP, 0, 20, 0, 0);
        tick(replay, robot -> {
            if (robot.time() == 0) {
                long deadline = System.nanoTime() + 30_000_000;
                while (System.nanoTime() < deadline) Thread.onSpinWait();
            }
        }, Controls.NONE, 5);
        assert replay.controlLoops == 2 : replay.controlLoops;
    }
    private static void piecePhysics() {
        Pose remote = new Pose(25, 25, 0);
        var still = com.pedropathing.math.Velocity.zero();
        assert PiecePhysics.radius(World.POLLEN) == 1.4 && PiecePhysics.radius(0) == 1.8;
        var shot = new World.Ball(World.POLLEN, 95, 100, 8);
        boolean bounced = false;
        for (int i = 0; i < 400; i++) {
            assert PiecePhysics.advance(shot, remote, still);
            bounced |= shot.vz > 0;
        }
        assert bounced && shot.z == 0 && shot.vz == 0;
        var roll = new World.Ball(World.POLLEN, 142.5, 110, 0);
        roll.vx = 45;
        assert PiecePhysics.advance(roll, remote, still);
        assert roll.vx < 0 && roll.x <= 142.6;
        var rim = new World.Ball(World.POLLEN, 143, 110, 10.6);
        rim.vx = 90;
        assert PiecePhysics.advance(rim, remote, still);
        assert rim.vx < 0 && rim.x > 142.6 : rim.x;
        var slow = new World.Ball(World.POLLEN, 80, 110, 0);
        slow.vx = .05;
        assert PiecePhysics.advance(slow, remote, still);
        assert slow.vx == 0 && slow.x > 80 && slow.x < 80.001;
        var away = new World.Ball(World.POLLEN, 143.99, 110, 16);
        away.vx = 45;
        assert !PiecePhysics.advance(away, remote, still);
        var pollen = new World.Ball(World.POLLEN, 80, 100, 0);
        var nectar = new World.Ball(0, 82.95, 100, 0);
        pollen.vx = 20;
        PiecePhysics.resolvePairs(java.util.List.of(pollen, nectar));
        assert nectar.vx > 0 && pollen.vx < 20;
        assert Math.abs(.055 * pollen.vx + .091 * nectar.vx - .055 * 20) < 1e-9;
        var pushed = new World.Ball(World.POLLEN, 33.9, 25, 0);
        assert PiecePhysics.advance(pushed, remote, new com.pedropathing.math.Velocity(30, 0, 0));
        assert pushed.x >= remote.x() + World.HALF + PiecePhysics.radius(pushed.kind) - 1e-8;
        assert pushed.vx > 30;
    }
    private static void fullWidthIntake() {
        var w = new World(Mode.TELEOP, 0, 20, 0, 0);
        w.setPose(new Pose(40, 35, 0));
        w.balls.clear();
        var left = new World.Ball(World.POLLEN, 51, 43, 0);
        var right = new World.Ball(World.POLLEN, 51, 27, 0);
        var side = new World.Ball(World.POLLEN, 51, 48, 0);
        var rear = new World.Ball(World.POLLEN, 29, 35, 0);
        var high = new World.Ball(World.POLLEN, 51, 35, 65);
        w.balls.addAll(java.util.List.of(left, right, side, rear, high));
        w.inventory.removeFirst();
        w.inventory.removeFirst();
        w.flowerLift = World.LIFT_RELEASE;
        w.robot.intake(true);
        w.step(NOTHING, Controls.NONE);
        assert w.inventory.size() == 3 && w.flowerLift > 20;
        assert w.balls.contains(high) : "Intake grabbed a piece above the roller";
        tick(w, NOTHING, Controls.NONE, 63);
        assert !w.balls.contains(left) && !w.balls.contains(right) : "Intake failed near a front corner";
        assert w.balls.contains(side) && w.balls.contains(rear) : "Intake pulled in a piece from outside the roller";
    }
    private static void teamIntakeRules() {
        var w = new World(Mode.AUTO, 0, 20, 0, 0);
        assert w.inventory.size() == 4;
        assert w.balls.size() == 8 : "Only the two gardens should start with loose pollen";
        assert w.score(1) == 10 : "Blue starts with six hive points and four garden points";
        w.setPose(new Pose(40, 35, 0));
        w.robot.setFloorNectarIntakeEnabled(false);
        w.balls.clear();
        var nectar = new World.Ball(0, 49.2, 35, 0);
        var pollen = new World.Ball(World.POLLEN, 50, 30, 0);
        w.balls.addAll(java.util.List.of(nectar, pollen));
        w.inventory.removeFirst();
        w.robot.intake(true);
        tick(w, NOTHING, Controls.NONE, 90);
        assert w.inventory.size() == 4 && w.inventory.stream().allMatch(kind -> kind == World.POLLEN);
        assert w.balls.contains(nectar) && !w.balls.contains(pollen);
        assert nectar.x > 51 : "The intake did not push away floor nectar";
    }
    private static void tileLinePollen() {
        var w = new World(Mode.AUTO, 0, 20, 0, 0);
        w.robot.stageTileLinePollen();
        w.robot.stageTileLinePollen();
        assert w.balls.size() == 12;
        assert w.balls.stream().noneMatch(b -> Field.loading(0).contains(b.x, b.y));
        assert w.balls.stream().filter(b -> b.x == Field.TILE && b.y > 133).count() == 4;
        assert w.balls.stream().anyMatch(b -> b.x == Field.TILE && b.y + PiecePhysics.radius(b.kind) == Field.SIZE);
        assert w.score(1) == 10;
        w.inventory.clear();
        w.setPose(new Pose(13.5, 135, 0));
        w.robot.intake(true);
        tick(w, NOTHING, Controls.NONE, 240);
        assert w.inventory.size() == 4 && w.balls.size() == 8;
    }

    private static void hiveInteriorBounce() {
        var chamber = new HiveInterior();
        var cell = new java.util.ArrayDeque<Integer>();
        var shot = new World.Ball(World.POLLEN, 8.5, 4, .2);
        shot.vx = 50;
        shot.vy = 25;
        shot.vz = -60;
        chamber.enter(shot, 0);
        chamber.advance(cell, World.STEP);
        assert shot.vx < 0 && shot.vz > 0 : "Shot should bounce off the panel and floor";
        assert chamber.contents(cell).size() == 1 && cell.isEmpty();
        for (int i = 2; i <= 80; i++) chamber.advance(cell, i * World.STEP);
        assert cell.size() == 1 && chamber.contents(cell).getFirst() == shot;
    }

    private static void hiveSpill() {
        var animated = new World(Mode.AUTO, 0, 20, 0, 0);
        animated.balls.clear();
        animated.inventory.removeLast();
        animated.setPose(new Pose(21, 21, 0));
        while (animated.tips[0] == 0 && animated.elapsed < 2) {
            animated.step(robot -> robot.launchAtHive(), Controls.NONE);
        }
        assert animated.tips[0] == 1;
        int flyingBefore = animated.balls.size();
        assert animated.visiblePieces().size() == flyingBefore + 6 + animated.cells.get(2).size();
        double start = animated.lastTipAt[0];
        double firstRelease = 0, lastRelease = 0;
        int released = 0;
        while (animated.elapsed < start + 2) {
            animated.step(NOTHING, Controls.NONE);
            int count = animated.balls.size() - flyingBefore;
            if (count > released) {
                if (firstRelease == 0) firstRelease = animated.elapsed;
                lastRelease = animated.elapsed;
                released = count;
            }
        }
        assert released == 6;
        assert animated.balls.stream().filter(ball -> ball.kind == 0).count() == 3;
        assert lastRelease - firstRelease >= .03 : lastRelease - firstRelease;
        assert animated.balls.stream().allMatch(ball -> ball.z == 0) : animated.visiblePieces();
    }

    private static void humanPlayerTips() {
        var w = new World(Mode.TELEOP, 0, 20, 0, 0);
        w.tips[0] = 2;
        w.cells.get(0).clear();
        w.cells.get(1).clear();
        w.inventory.clear();
        w.robot.setFloorNectarIntakeEnabled(false);
        w.robot.setHumanPlayerNectarIntakeEnabled(true);
        w.setPose(new Pose(13.7, 103, Math.PI));
        w.feed();
        w.robot.intake(true);
        tick(w, NOTHING, Controls.NONE, 100);
        w.feed();
        tick(w, NOTHING, Controls.NONE, 100);
        w.feed();
        assert w.released[0] == 2 : w.released[0];
        assert w.inventory.size() == 2 && w.inventory.stream().allMatch(kind -> kind == 0) : w.inventory;
        w.robot.intake(false);
        // Stage pollen loads to isolate scoring from the collection route.
        loadAndShoot(w, 2);
        assert w.tips[0] == 2 && w.cells.get(0).size() == 4 : w.cells;
        loadAndShoot(w, 2);
        assert w.tips[0] == 2 : "Two nectar and four pollen should be too light";
        loadAndShoot(w, 1);
        assert w.tips[0] == 3 : w.cells;

        w.elapsed = 60.01;
        w.setPose(new Pose(13.7, 103, Math.PI));
        w.robot.intake(true);
        for (int i = 0; i < 3; i++) {
            w.feed();
            tick(w, NOTHING, Controls.NONE, 100);
        }
        assert w.released[0] == 5 && w.inventory.size() == 3 : w.inventory;
        w.robot.intake(false);
        loadAndShoot(w, 1);
        assert w.tips[0] == 3 : w.cells;
        loadAndShoot(w, 2);
        assert w.tips[0] == 4 : w.cells;
    }

    private static void loadAndShoot(World w, int pollen) {
        for (int i = 0; i < pollen; i++) w.inventory.add(World.POLLEN);
        assert w.inventory.size() <= World.MAX_CONTROLLED;
        w.setPose(w.tips[0] % 2 == 0 ? new Pose(21, 21, 0) : new Pose(28, 119, 0));
        tick(w, robot -> robot.launchAtHive(), Controls.NONE, 700);
        assert w.inventory.isEmpty() : w.inventory;
    }

    private static void mechanics() {
        var w = new World(Mode.TELEOP, 0, 20, 0, 0);
        w.setPose(new Pose(21, 21, 0));
        assert !w.robot.launchAtHive() : "Turret fired before aligning";
        tick(w, NOTHING, Controls.NONE, 120);
        assert w.turretYaw > .4 : w.turretYaw;
        assert w.robot.launchAtHive();
        tick(w, NOTHING, Controls.NONE, 200);
        assert w.inventory.size() == 3;
        assert w.cells.getFirst().size() == 4 : w.cells;
        for (int i = 0; i < 2; i++) {
            assert w.robot.launchAtHive();
            tick(w, NOTHING, Controls.NONE, 200);
        }
        assert w.tips[0] == 1 : w.cells;
        assert w.released[0] == 0;
        w.feed();
        assert w.released[0] == 1;
        w.setPose(new Pose(15, 48.61, Math.PI));
        Program place = Robot::placeInFlower;
        tick(w, place, Controls.NONE, 200);
        assert w.flowerLift == World.LIFT_HOME && w.flowers.get(3).size() == 4;
        w.elapsed = 61;
        w.setPose(new Pose(15, 48.61, Math.PI / 2));
        tick(w, place, Controls.NONE, 170);
        assert w.flowers.get(3).size() == 4 && w.inventory.size() == 1;
        tick(w, NOTHING, Controls.NONE, 180);
        w.setPose(new Pose(15, 48.61, Math.PI));
        tick(w, place, Controls.NONE, 60);
        assert w.flowerLift > World.LIFT_HOME && w.flowerLift < World.LIFT_RELEASE;
        assert w.flowers.get(3).size() == 4;
        tick(w, place, Controls.NONE, 150);
        assert w.flowers.get(3).size() == 5;
        tick(w, NOTHING, Controls.NONE, 180);
        assert Math.abs(w.flowerLift - World.LIFT_HOME) < 1e-8;
        w.setPose(new Pose(20.4, 48.61, Math.PI));
        w.robot.intake(true);
        tick(w, NOTHING, Controls.NONE, 90);
        assert w.inventory.isEmpty() : "Raised ramp collected pollen from a flower";
        w.robot.setFlowerRampLowered(true);
        tick(w, NOTHING, Controls.NONE, 40);
        assert w.inventory.isEmpty() && !w.robot.flowerRampDown() : "Pickup occurred before the ramp finished lowering";
        tick(w, NOTHING, Controls.NONE, 150);
        assert w.inventory.size() > 0 && w.robot.flowerRampDown();
        w.flowers.get(3).addFirst(0);
        int stored = w.inventory.size();
        tick(w, NOTHING, Controls.NONE, 120);
        assert w.flowers.get(3).peekFirst() == 0 && w.inventory.size() == stored;
    }
    private static void mecanumProfile() {
        var w = new World(Mode.TELEOP, 0, 20, 0, 0);
        var setup = new MecanumProfile(550, 104, 1, .75, .80);
        assert Math.abs(setup.freeSpeedInchesPerSecond() - 117.9128) < .01;
        w.robot.configureMecanum(setup);
        assert Math.abs(w.forwardSpeed - 88.4346) < .01;
        assert Math.abs(w.strafeSpeed - 70.7477) < .01;
        var config = ((com.pedropathing.algorithm.Foresight) w.robot.follower().algorithm()).config;
        assert config.maxAchievableForwardVelocity.get() == w.forwardSpeed;
        assert config.maxAchievableStrafeVelocity.get() == w.strafeSpeed;
    }
    private static void projectWorker() throws Exception {
        Path manifest = Path.of("examples", "ftc-project", SourceProject.MANIFEST);
        var session = new RunSession("", manifest, new RunSession.Settings(Mode.TELEOP, 0, 20, 0, 2),
                System.err::println);
        session.input = new Controls(1, 0, 0, false, false, false, false, false);
        Thread thread = Thread.ofVirtual().start(session);
        try {
            long deadline = System.nanoTime() + 8_000_000_000L;
            while (System.nanoTime() < deadline && (session.frame == null || session.frame.elapsed() < .4)) {
                if (session.status.contains("failed")) break;
                Thread.sleep(30);
            }
            Frame frame = session.frame;
            assert frame != null : session.status;
            assert "Shared TeamCode".equals(frame.telemetry().get("Source")) : frame.telemetry();
            assert frame.pose().x() > 15 : frame.pose();
        } finally {
            session.close("Test done");
            thread.join(1500);
        }
    }
    private static void worker() throws Exception {
        Path source = Path.of("examples", "RobotCode.java");
        var session = new RunSession(Files.readString(source), new RunSession.Settings(Mode.AUTO, 0, 20, 2, 2),
                System.err::println);
        Thread thread = Thread.ofVirtual().start(session);
        try {
            long end = System.nanoTime() + 13_000_000_000L;
            while (System.nanoTime() < end && (session.frame == null || session.frame.elapsed() < 10)) {
                if (session.status.contains("failed") || session.status.contains("error")) break;
                Thread.sleep(30);
            }
            Frame last = session.frame;
            assert last != null : session.status;
            assert last.elapsed() >= 10 : session.status;
            assert last.trail().size() > 15 : "Robot did not follow the path: " + last.pose();
            assert last.tips()[0] >= 1 : "Auto missed its hive: " + last.pose() + " " + last.inventory();
            assert last.pose().distance(new Pose(15, 108, .1)) < 3 : last.pose();
            session.paused = true;
            Thread.sleep(65);
            double before = session.frame.elapsed();
            session.step = true;
            Thread.sleep(100);
            assert Math.abs(session.frame.elapsed() - before - .005) < .00001;
        } finally {
            session.close("Test done");
            thread.join(1500);
        }
        var broken = new RunSession("public class RobotCode { failed syntax }",
                new RunSession.Settings(Mode.AUTO, 0, 20, 2, 2), ignored -> {});
        broken.run();
        assert broken.status.contains("failed") && broken.frame == null;
    }
    private static void cadAndView() throws IOException {
        Path obj = Files.createTempFile("ducksim-mesh-", ".obj");
        Path stl = Files.createTempFile("ducksim-mesh-", ".stl");
        try {
            Files.writeString(obj, """
                    v 0 0 0
                    v 25.4 0 0
                    v 25.4 25.4 0
                    v 0 25.4 0
                    f -4 -3 -2 -1
                    """);
            RobotMesh mesh = RobotMesh.load(obj, RobotMesh.Units.MM, 90, true);
            assert mesh.faces().size() == 2;
            assert Math.abs(mesh.faces().getFirst().c().z() - 1) < 1e-8;
            var binary = ByteBuffer.allocate(134).order(ByteOrder.LITTLE_ENDIAN);
            binary.position(80);
            binary.putInt(1);
            binary.position(96);
            for (float v : new float[]{0, 0, 0, 20, 0, 0, 20, 10, 14}) binary.putFloat(v);
            Files.write(stl, binary.array());
            assert RobotMesh.load(stl, RobotMesh.Units.FIT, 0, false).faces().size() == 1;
            Files.writeString(stl, """
                    solid robot
                      facet normal 0 0 1
                        outer loop
                          vertex 0 0 0
                          vertex 1 0 0
                          vertex 0 1 0
                        endloop
                      endfacet
                    endsolid robot
                    """);
            assert RobotMesh.load(stl, RobotMesh.Units.INCH, 0, false).faces().size() == 1;
            Files.writeString(obj, "v NaN 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3");
            try {
                RobotMesh.load(obj, RobotMesh.Units.FIT, 0, false);
                throw new AssertionError("Invalid OBJ accepted");
            } catch (IOException expected) {
                assert expected.getMessage().contains("nonfinite");
            }
            var view = new Arena3D();
            view.setSize(900, 680);
            view.frame = Frame.from(new World(Mode.AUTO, 0, 20, 2, 2));
            var initial = render(view);
            view.dispatchEvent(new MouseEvent(view, MouseEvent.MOUSE_PRESSED, 0, 0, 400, 290, 1, false));
            view.dispatchEvent(new MouseEvent(view, MouseEvent.MOUSE_DRAGGED, 0, 0, 485, 312, 0, false));
            var orbit = render(view);
            assert different(initial, orbit) > 3000 : "Camera drag did not change field projection";
            view.mesh = mesh;
            assert different(orbit, render(view)) > 100 : "Imported robot geometry did not reach the renderer";
            String preview = System.getenv("DUCKSIM_3D_PREVIEW");
            if (preview != null) ImageIO.write(initial, "png", Path.of(preview).toFile());
        } finally {
            Files.deleteIfExists(stl);
            Files.deleteIfExists(obj);
        }
    }
    private static BufferedImage render(Arena3D panel) {
        var image = new BufferedImage(panel.getWidth(), panel.getHeight(), BufferedImage.TYPE_INT_RGB);
        var graphics = image.createGraphics();
        try { panel.paint(graphics); }
        finally { graphics.dispose(); }
        return image;
    }
    private static int different(BufferedImage a, BufferedImage b) {
        int count = 0;
        for (int y = 0; y < a.getHeight(); y++) {
            for (int x = 0; x < a.getWidth(); x++) {
                if (a.getRGB(x, y) != b.getRGB(x, y)) count++;
            }
        }
        return count;
    }
    private static void tick(World w, Program p, Controls c, int count) {
        for (int i = 0; i < count; i++) w.step(p, c);
    }
}
