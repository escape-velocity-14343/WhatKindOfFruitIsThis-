package ducksim;

/** Nominal chassis rectangle and footprint of the lowered flower ramp, in inches. */
public record ChassisProfile(double length, double width, double loweredReach, double rampWidth) {
    public static final ChassisProfile STANDARD = new ChassisProfile(17, 17, 12.5, 9);

    public ChassisProfile {
        if (!Double.isFinite(length + width + loweredReach + rampWidth)
                || length <= 0 || width <= 0 || loweredReach < length / 2 || rampWidth <= 0 || rampWidth > width
                || length > Field.SIZE || width > Field.SIZE || loweredReach > Field.SIZE) {
            throw new IllegalArgumentException("Invalid chassis or ramp dimensions.");
        }
    }

    public static ChassisProfile millimeters(double length, double width, double loweredReach, double rampWidth) {
        return new ChassisProfile(length / 25.4, width / 25.4, loweredReach / 25.4, rampWidth / 25.4);
    }

    double halfLength() { return length / 2; }
    double halfWidth() { return width / 2; }
    double intakeAxle() { return halfLength() + .7; }
}
