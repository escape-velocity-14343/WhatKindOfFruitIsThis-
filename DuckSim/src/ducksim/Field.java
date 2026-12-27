package ducksim;

import java.awt.geom.Rectangle2D;

final class Field {
    static final double SIZE = 144;
    static final double TILE = SIZE / 6;
    // STEP v26-27.2 uses +X toward blue, +Z toward the audience, meters from midfield.
    // Staged flower pollen shares the opening centerline at CAD coordinates ±.5942 and ±1.7282.
    static final double[][] FLOWERS = {{48.61, 140.04}, {140.04, 95.39}, {95.39, 3.96}, {3.96, 48.61}};
    static final Rectangle2D.Double FRAME = rect(49, 59, 46, 26);
    static final double FLOWER_BASE = .4, FLOWER_OPENING = 21.5;
    static Rectangle2D.Double loading(int side) {
        return side == 0 ? rect(0, 96, 11, 24) : rect(133, 24, 11, 24);
    }
    static Rectangle2D.Double garden(int side) {
        return side == 0 ? rect(0, 0, 24, 2) : rect(120, 142, 24, 2);
    }
    static Rectangle2D.Double rect(double x, double y, double w, double h) {
        return new Rectangle2D.Double(x, y, w, h);
    }
}
