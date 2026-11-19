package dev.vexelray.sim.physics.demo;

import dev.vexelray.gui.core.Feed;
import sibarum.atchung.Topic;

/**
 * What {@link Screen} and {@link Physics} tell each other: the topics, declared once, and what each carries. Every
 * payload is a record of values; the feeds are the one handle among them, made to be shared.
 */
final class Messages {

    private Messages() {
    }

    /** Start again: the water still, the box let go above it, at {@code density} kilograms a cubic metre. A sample. */
    static final Topic<Start> START_TOPIC = Topic.state(Start.class);

    record Start(double density) {
    }

    /**
     * How the light on the pool's floor is bent apart by colour: {@code dispersion} times water's own, which at this
     * depth parts the colours by less than a millimetre. A sample.
     */
    static final Topic<Light> LIGHT_TOPIC = Topic.state(Light.class);

    record Light(double dispersion) {
    }

    /** Whether the world is held. A sample. */
    static final Topic<Clock> CLOCK_TOPIC = Topic.state(Clock.class);

    record Clock(boolean paused) {
    }

    /** Run the next world step, if one is due: the physics lane's to itself, by its timer. A sample. */
    static final Topic<Next> NEXT_TOPIC = Topic.state(Next.class);

    record Next() {
    }

    /**
     * Where the picture is kept, once: the water's grid of node masses in {@code water}, {@code nodes} along each side
     * of a box {@code width} metres across, with the light on its floor after it, {@code light} texels a side, and the box's step in {@code box}. An edge.
     */
    static final Topic<Shown> SHOWN_TOPIC = Topic.edge(Shown.class);

    record Shown(Feed water, Feed box, int nodes, int light, double width) {
    }

    /** The readings, the newest only. A sample. */
    static final Topic<Report> REPORT_TOPIC = Topic.state(Report.class);

    /**
     * One report.
     *
     * @param time      seconds of world time since the start
     * @param height    the box's centre above the floor, in metres
     * @param expected  where Archimedes puts it, floating at rest
     * @param speed     how fast it moves up or down, in metres a second
     * @param lift      the water's force up on it, in newtons, over the last interval
     * @param weight    its weight, in newtons
     * @param density   its density, in kilograms a cubic metre
     * @param keepingUp world time over wall time, lately: 1 is on time
     * @param stepMs    what a world step costs on the physics lane, averaged
     * @param exchanges the coupling's exchanges in a world step
     * @param problem   why there is no physics, or an empty string
     */
    record Report(double time, double height, double expected, double speed, double lift, double weight,
                  double density, double keepingUp, double stepMs, int exchanges, String problem) {

        static final Report NONE = new Report(0, 0, 0, 0, 0, 0, 0, 1, 0, 0, "");
    }

    /** A key or a button. An edge. */
    static final Topic<Press> PRESS_TOPIC = Topic.edge(Press.class);

    record Press(Act act) {
    }

    enum Act { PAUSE, RESET }
}
