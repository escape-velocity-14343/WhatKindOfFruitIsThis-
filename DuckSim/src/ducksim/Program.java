package ducksim;

/** A cooperative iterative robot program. Keep each callback short. */
public interface Program {
    default void init(Robot robot) {}
    default void start(Robot robot) {}
    void loop(Robot robot);
    default void stop(Robot robot) {}
}
