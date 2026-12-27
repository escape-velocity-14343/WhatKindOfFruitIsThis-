# Share code between Android Studio and DuckSim

1. Open your [FTC SDK checkout](https://github.com/FIRST-Tech-Challenge/FtcRobotController) in Android Studio. Copy this starter's `ducksim.properties`, `sim` folder, and the **contents** of `TeamCode/src/main/java` into the corresponding locations in your checkout. Keep your existing TeamCode files.
2. In DuckSim choose **Code → Open project** and select your checkout or its `ducksim.properties` file. Pick **TeleOp** or **Autonomous**, then click **Run**.
3. Edit `DriveLogic.java` in Android Studio, save it, and click **Run** again in DuckSim. Each run compiles from disk. Commit the manifest and source files with the rest of your robot project.

`DriveLogic` is shared by the desktop adapter and the Android OpMode. Put reusable decision logic in hardware-independent classes. Put FTC SDK hardware calls in Android OpModes and DuckSim hardware calls in the desktop adapter. The desktop compiler follows the simulator entry and its dependencies, so it doesn't need to compile other SDK-only classes in TeamCode. The `sim` root stays outside the Android build.

The starter's Android drive sample is disabled. It illustrates motor mapping and needs the team's configuration before on-robot use. Pedro paths built with the bundled v3 Core API can run in the desktop adapter. Shared Pedro path classes also need a matching dependency in the Android checkout.
