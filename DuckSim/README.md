# DuckSim

DuckSim is a Windows desktop FTC practice simulator for Escape Velocity. It runs Java robot programs on a single-robot BIOBUZZ field with a generic 17-inch mecanum robot and Pedro Pathing v3 Core. Autonomous opens in 3D. TeleOp and Full Match use the top-down 2D field.

## Start driving

1. Extract the entire `DuckSim-Windows.zip` archive. Open `DuckSim/DuckSim.exe`. The ZIP includes the Java runtime and compiler.
2. Select **Autonomous**, **TeleOp**, or **Full match**, then choose the alliance and click **Run**. The bundled program runs a curved autonomous route, shoots its preloads, and parks. In TeleOp it runs the drive and mechanism controls below.
3. Use **Pause**, **Step 5 ms**, **Resume**, **Stop**, or **Reset**. A step advances the physics by 5 ms. The program runs on its configured control-loop schedule, so it may take several steps to reach the next callback.

In Autonomous, use the **3D / 2D** toggle to switch views during the same run. Drag to orbit, scroll to zoom, and double-click to reset the camera. Use **Path** and **Trail** to show the Pedro target and actual robot motion. **Step** appears when the run is paused.

| Action | Keyboard | Windows XInput |
| --- | --- | --- |
| Drive and strafe | W A S D | Left stick |
| Turn | Q / E | Right stick |
| Intake | Space | A |
| Launch | F | B |
| Place in flower | G | X |
| Drop toward garden | X | Y |
| Feed eligible nectar | H | Right bumper |
| Stop the run | Esc | |

The generic robot has a full-width roller across its front bumper. Hold **Space** to pick up loose pieces. For a flower, face its bottom opening and hold **R** or **LB** to lower the ramp while running the intake. The ramp must finish lowering before pickup. Nectar at the bottom blocks pollen pickup. The top-scoring lift has its own outlet. Face the top opening from about 11 inches away and hold **G** in the last minute of TeleOp. Move slowly and center the outlet over the flower. Nectar feeds become available after a hive tip or in the last minute. A full match runs 30 s autonomous, an 8 s transition, and 120 s TeleOp.

## Android Studio and GitHub

Use **Code → Open project** to select a checkout with a `ducksim.properties` manifest. **Run** recompiles from the saved files each time. The [FTC starter](examples/ftc-project) is also included in the Windows release as **FTC Starter**. It shows how to keep shared logic in `TeamCode` and the DuckSim adapter in `sim`, so GitHub can track both in one checkout.

You can also open that project directly with `DuckSim.exe --project "C:\path\to\your\ftc-checkout"`. In an Android Studio External Tool, use the DuckSim executable as the program and `--project "$ProjectFileDir$"` as the arguments.

A project manifest can list local desktop-compatible JARs in the optional comma-separated `libraries` setting. JAR paths are relative to the checkout. Add `--run-teleop` after the project path to start TeleOp immediately.

Open the Escape Velocity checkout once, then use the routine dropdown next to **Autonomous** or **Full match** to switch between **Auto_RED** and **AutoRed3Tip**. Press **Run** to start the selected routine. To add another option, put a `ducksim-*.properties` manifest next to `ducksim.properties`, point its `entry` at the routine's simulator adapter, and set `name` to the label you want to see in the dropdown. Reopen the project to discover new manifests.

For human-player practice, select **Full match** and **Red**. In TeleOp, press **H** to stage an eligible nectar on the loading-zone floor, then face it with the front roller and hold **Space**. The team adapter accepts those nectar pieces and continues to skip loose nectar spilled elsewhere.

**AutoRed3Tip** starts with four pollen in the robot's magazine and four loose pollen in a north–south row on the first tile seam west of the north flower. The row sits at x = 24 inches, with the first ball touching the north wall and the other three lined up south of it. The robot approaches from the south and drives straight up the seam to collect the four pieces with its front roller. This is a simulator layout. A tournament partner's floor preloads must start in contact with their robot under BIOBUZZ G304.

At the start of TeleOp, hold **Space** and tap **H** twice about half a second apart to collect two human-player nectar. A fourth tip from an empty hive can use those two nectar and five pollen across at least two loads. The northwest shooting spot is approximately (28, 119) in DuckSim's **Telemetry** coordinates.

## Repeatable loop benchmark

```powershell
./scripts/benchmark.ps1 -Project 'C:\path\to\checkout' -OutFile build/loop-baseline.json
./scripts/benchmark.ps1 -Project 'C:\path\to\checkout' -Baseline build/loop-baseline.json
```

The benchmark recompiles the selected adapter and its project sources, warms up the JVM, and replays the same TeleOp inputs without a window. It reports desktop callback time, simulated bus cost, modeled loop intervals, budget misses, and motion checks. The wrapper runs three fresh processes by default and compares median p95 against a baseline with matching settings. A standalone single run is available through `java -jar build/DuckSim.jar --benchmark <project>`. These are desktop/simulated results. Full on-hub timing requires the real FTC app and hardware.

## Run your Java code

Open **Code** to edit the example or open a source file. Use a public no-argument class called `RobotCode`, in the default package, implementing `ducksim.Program`. **Run** (Ctrl+Enter) builds the current source and starts a fresh simulation. **Console** shows build errors, runtime exceptions, and messages from `robot.log`. **Save** (Ctrl+S) writes the editor source to disk.

```java
import ducksim.*;
import static com.pedropathing.api.Paths.line;
import com.pedropathing.math.Pose;

public class RobotCode implements Program {
    @Override public void start(Robot robot) {
        if (robot.phase() == Phase.AUTO) {
            Pose from = robot.pose();
            Pose to = new Pose(robot.blue() ? 112 : 32, from.y(), from.heading());
            robot.follow(line(from, to).constant(from));
        }
    }

    @Override public void loop(Robot robot) {
        if (robot.phase() == Phase.TELEOP) {
            Controls pad = robot.controls();
            robot.drive(pad.forward(), pad.left(), pad.turn());
        }
        robot.telemetry("Pose", robot.pose());
        robot.telemetry("Loop ms", robot.loopSeconds() * 1000);
    }
}
```

- `init` runs after each successful build. Use it to set the starting pose and configure hubs. `start` and `stop` run at timed phase boundaries. Stopping a run from the UI terminates its worker directly.
- Use inches, radians, +X right, +Y up, and positive heading counterclockwise. `robot.follow(Path)` shows the planned path and runs Pedro Foresight through the simulated hubs and drivetrain. DuckSim updates the follower once per control loop. Use `robot.follower().isBusy()` to sequence paths. Release the follower with `robot.follower().stop()` before issuing direct drive commands in the same phase.
- The control hub's ports 0–3 are front-left, front-right, rear-left, rear-right. Expansion port 0 controls the intake. Both expose motor commands, encoder samples, battery voltage and bulk-cache behavior through `ducksim.Hub`. Use `setCacheMode(Hub.Cache.MANUAL)` and `clearBulkCache()` to test manual cache logic.
- **Settings** controls the loop period, seeded timing jitter, and simulated bus latency. The default values are 20 ms, ±2 ms, and 2 ms per transaction. Each loop is quantized to the 5 ms physics tick. Simulated bus transactions can extend the period. Desktop callback time is reported separately, so PC slowdowns do not alter a replay's simulated clock. Use on-robot telemetry to tune the timing.
- Run Java you trust. The worker process is stoppable, but Java still runs with your account's filesystem and network access.

## Import a robot CAD mesh

Export the robot assembly from your CAD tool as an STL or OBJ. In DuckSim, choose **Robot CAD → Import robot STL or OBJ**. Pick the up axis and rotation so the robot's front points along +X. Choose millimeters or inches to preserve the export scale, or fit the mesh to the generic robot's 17-inch footprint. Imported geometry is centered in the chassis and rests on the floor. Use **Robot CAD → Use default robot** to restore the generic model.

The imported mesh replaces the visualization in Autonomous 3D for the current app session. Motion, mechanisms, and collision size still use the generic robot profile. Export a simplified mesh for smooth playback, ideally a few thousand triangles. The importer supports binary and ASCII STL and vertex/face OBJ geometry, with a limit of 32 MB and 120,000 triangles.

DuckSim shows the turret's current aim over a loaded chassis mesh. `setTurretYaw(radians)` commands its angle relative to the chassis. `launch(power)` fires in that direction. `launchAtHive()` aims, waits for alignment, and estimates launch power from the active bucket. The bundled TeleOp uses this on **F**.

Use `robot.configureMecanum(new MecanumProfile(rpm, diameterMm, motorTurnsPerWheel, loadedFraction, strafeFraction))` in `init` to set the physics speed and the corresponding desktop Pedro limits. The geometry gives a no-load speed estimate. Measure the real robot before changing its Pedro tuning.

DuckSim uses a 5 ms physics step. A falling piece resolves its floor impact at the contact time within that step, then advances through the remaining time as a bounce or a roll. Near the top of a wall, the sphere's contact width narrows so it can graze or clear the rim. Robot wall and obstacle contacts allow travel up to contact and then permit clear tangential motion. Bounce, traction, and launcher coefficients remain simulator estimates. Repeatable runs measure consistency in DuckSim.

Made shots carry their entry velocity into the hive cell. Pieces collide with the cell panels and each other during a short settling window. When the cell tips, pieces start rolling toward the lip from their positions inside it.

Use `robot.configureChassis(ChassisProfile.millimeters(length, width, loweredReach, rampWidth))` to size the chassis and ramp together. Measure lowering reach from the chassis center. The simulator checks for contact with the ramp as it moves. `robot.setFlowerRampLowered(true)` commands deployment, and `robot.flowerRampDown()` reports when it's fully lowered.

## Field and simulation scope

The field uses nominal 144-inch Pedro coordinates. Flower centerlines and starting hive cell targets came from the official STEP assembly v26-27.2. Loading zones, gardens, and opening dimensions follow FIRST's diagrams and acceptance checklist. Reference geometry is in the [official playing-field resources](https://ftc-resources.firstinspires.org/ftc/archive/2027/field) and the [Competition Manual, sections 9–10](https://ftc-resources.firstinspires.org/ftc/game/manual).

Pollen and nectar use the published diameters and weights. The fixed 5 ms simulation models gravity, floor bounce, rolling resistance, mass-dependent piece collisions, chassis pushes, and contact with the boards. Flower placement checks clearance around the 4-inch top opening. The hive uses paired tilting cells, a 20 × 14 inch slanted opening, a rim clearance test, and a mass threshold calibrated to the field acceptance quantities. A tipped cell spills after the swing. Bounce, turret slew, and the chassis remain approximations. [FIRST hive dimensions](https://ftc-resources.firstinspires.org/ftc/game/manual-09#page=8) · [AndyMark scoring-element specifications](https://ftc.andymark.com/products/biobuzz-scoring-elements)

The hub model approximates timing, cached reads, and delayed commands. Android FTC SDK OpModes, REV firmware, camera pipelines, and device-specific behavior require separate adapters. Shared Java decision logic and Pedro paths can be carried over through the DuckSim API. The practice field does not yet model multiple robots, refereeing or ranking points, or the actual Escape Velocity robot.

## Build from source

Use Windows, PowerShell 7, and a JDK 25 or newer. Set `JAVA_HOME` to Temurin JDK 25 for a distributable Windows package. The build uses the vendored Pedro Java sources and needs no Maven downloads.

```powershell
pwsh -NoProfile -File scripts/build.ps1 -Test -Package
java --enable-native-access=ALL-UNNAMED -jar build/DuckSim.jar
```

The GitHub Actions workflow builds and tests both the JAR and the standalone Windows image. Download the workflow artifact and extract the nested Windows ZIP to run it. The repository includes Pedro's [third-party license](vendor/pedro/LICENSE).
