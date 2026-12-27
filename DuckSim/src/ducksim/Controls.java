package ducksim;

public record Controls(double forward, double left, double turn, boolean intake,
                       boolean launch, boolean place, boolean drop, boolean feed, boolean lowerRamp) {
    public Controls(double forward, double left, double turn, boolean intake,
                    boolean launch, boolean place, boolean drop, boolean feed) {
        this(forward, left, turn, intake, launch, place, drop, feed, false);
    }
    public static final Controls NONE = new Controls(0, 0, 0, false, false, false, false, false);
}
