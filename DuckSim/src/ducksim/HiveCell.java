package ducksim;

/** Shared geometry for rendering, aiming, projectile entry and the tipping motion. */
record HiveCell(double x, int direction, double y, double bottom, double tilt) {
    static final double WIDTH = 20, HEIGHT = 14, DEPTH = 12;
    static final double PIVOT_HEIGHT = 43.95, PIVOT_Y = 72;
    static final double LOW_LIP_HEIGHT = 53.5, LOW_LIP_OFFSET = 20.06;
    static final double TILT = Math.PI / 6;

    static double raisedFraction(boolean up, double sinceTip) {
        double progress = World.clamp(sinceTip / World.HIVE_TIP_SECONDS, 0, 1);
        double blend = progress * progress * (3 - 2 * progress);
        return up ? blend : 1 - blend;
    }

    static double storedOffset(int slot) { return (slot % 5 - 2) * 3.65; }
    static double storedDepth(int slot) { return 8.8 - (slot / 5) * 3.5 + (slot % 5 - 2) * .22; }

    static HiveCell at(int index, double raised) {
        int side = index / 2;
        int outward = (index == 0 || index == 3) ? -1 : 1;
        double rotation = 2 * TILT * (raised - 1);
        double pivotToLip = LOW_LIP_HEIGHT - PIVOT_HEIGHT;
        double y = PIVOT_Y + outward * (LOW_LIP_OFFSET * Math.cos(rotation) - pivotToLip * Math.sin(rotation));
        double z = PIVOT_HEIGHT + LOW_LIP_OFFSET * Math.sin(rotation) + pivotToLip * Math.cos(rotation);
        return new HiveCell(side == 0 ? 59.25 : 84.75, outward, y, z, TILT + rotation);
    }
    double yAt(double lift, double depth) {
        return y - direction * (lift * Math.sin(tilt) + depth * Math.cos(tilt));
    }
    double zAt(double lift, double depth) {
        return bottom + lift * Math.cos(tilt) - depth * Math.sin(tilt);
    }
    double signedDistance(double py, double pz) {
        return direction * (py - y) * Math.cos(tilt) + (pz - bottom) * Math.sin(tilt);
    }
    double heightInOpening(double py, double pz) {
        return -direction * (py - y) * Math.sin(tilt) + (pz - bottom) * Math.cos(tilt);
    }
    double normalY() { return direction * Math.cos(tilt); }
    double normalZ() { return Math.sin(tilt); }
}
