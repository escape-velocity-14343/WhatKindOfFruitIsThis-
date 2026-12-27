package org.firstinspires.ftc.vision;

/** Provides logical view IDs for OpModes that allocate camera views. */
public final class VisionPortal {
    public enum MultiPortalLayout { VERTICAL, HORIZONTAL }
    public static int[] makeMultiPortalView(int count, MultiPortalLayout layout) {
        return java.util.stream.IntStream.range(0, count).toArray();
    }
}
