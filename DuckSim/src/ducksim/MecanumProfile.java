package ducksim;

/** Wheel-side speed and empirical load factors for a simulated drivetrain. */
public record MecanumProfile(double motorRpm, double wheelDiameterMm, double motorTurnsPerWheel,
                             double loadedFraction, double strafeFraction) {
    public MecanumProfile {
        if (!Double.isFinite(motorRpm + wheelDiameterMm + motorTurnsPerWheel + loadedFraction + strafeFraction)
                || motorRpm <= 0 || wheelDiameterMm <= 0 || motorTurnsPerWheel <= 0
                || loadedFraction <= 0 || loadedFraction > 1 || strafeFraction <= 0 || strafeFraction > 1) {
            throw new IllegalArgumentException("Invalid mecanum profile dimensions or speed factors.");
        }
    }
    public double freeSpeedInchesPerSecond() {
        return motorRpm / motorTurnsPerWheel / 60 * Math.PI * wheelDiameterMm / 25.4;
    }
    public double forwardInchesPerSecond() { return freeSpeedInchesPerSecond() * loadedFraction; }
    public double strafeInchesPerSecond() { return forwardInchesPerSecond() * strafeFraction; }
}
