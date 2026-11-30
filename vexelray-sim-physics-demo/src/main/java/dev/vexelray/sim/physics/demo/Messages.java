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

    /**
     * Start again: the water still, and a box of {@code hull}'s size let go above it, at {@code density} kilograms a
     * cubic metre, its lowest corner {@code drop} metres above the surface, turned {@code tilt} degrees about the axis
     * across the tank's depth. The water is {@code nodes} along each side, its particles eight a cell, and a stretched
     * particle keeps {@code cohesion} of its pull (Flip3's params). A sample.
     */
    static final Topic<Start> START_TOPIC = Topic.state(Start.class);

    record Start(double density, Hull hull, double drop, double tilt, int nodes, double cohesion) {
    }

    /** The box's sizes offered: its half-extents, in metres. */
    enum Hull {
        SLAB(0.15, 0.08, 0.15, "Slab 30 cm"),
        CUBE(0.10, 0.10, 0.10, "Cube 20 cm"),
        RAFT(0.20, 0.04, 0.20, "Raft 40 cm"),
        PLANK(0.25, 0.05, 0.08, "Plank 50 cm");

        final double hx;
        final double hy;
        final double hz;
        final String label;

        Hull(double hx, double hy, double hz, String label) {
            this.hx = hx;
            this.hy = hy;
            this.hz = hz;
            this.label = label;
        }

        double volume() {
            return 8 * hx * hy * hz;
        }
    }

    /**
     * A shove to the box while it runs: {@code (du, dv, dw)} added to its velocity, in metres a second, and
     * {@code (dox, doy, doz)} to its angular velocity, in radians a second, both in the world's frame. An edge: every
     * shove counts.
     */
    static final Topic<Kick> KICK_TOPIC = Topic.edge(Kick.class);

    record Kick(double du, double dv, double dw, double dox, double doy, double doz) {
    }

    /**
     * The shoves held now, summed: {@code (au, av, aw)} added to the box's velocity every second it runs, in metres a
     * second squared, and {@code (aox, aoy, aoz)} to its angular velocity, in radians a second squared, in the world's
     * frame. State: only what is held now counts, and nothing held is all zeros.
     */
    /**
     * Whether air is let out of the pool's floor under the box, as from an air stone: while a hold is down. State.
     */
    static final Topic<Air> AIR_TOPIC = Topic.state(Air.class);

    record Air(boolean on) {
    }

    static final Topic<Push> PUSH_TOPIC = Topic.state(Push.class);

    record Push(double au, double av, double aw, double aox, double aoy, double aoz) {

        static final Push NONE = new Push(0, 0, 0, 0, 0, 0);

        boolean none() {
            return equals(NONE);
        }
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
     * Where the picture is kept, once a generation: the water's grid of node masses in {@code water}, {@code nodes}
     * along each side of a box {@code width} metres across, with the light on its floor after it, {@code light} texels
     * a side, and the box's step in {@code box}. A new generation comes when the water's nodes change. An edge.
     */
    static final Topic<Shown> SHOWN_TOPIC = Topic.edge(Shown.class);

    record Shown(long id, Feed water, Feed box, int nodes, int light, int bubbles, int spray, double width) {
    }

    /** The window draws generation {@code id} now, so the water's feeds before it may close. An edge. */
    static final Topic<Showing> SHOWING_TOPIC = Topic.edge(Showing.class);

    record Showing(long id) {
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
     * @param tilt      how far its own up is from the world's, in degrees
     * @param lift      the water's force up on it, in newtons, over the last interval
     * @param weight    its weight, in newtons
     * @param density   its density, in kilograms a cubic metre
     * @param keepingUp world time over wall time, lately: 1 is on time
     * @param stepMs    what a world step costs on the physics lane, averaged
     * @param exchanges the coupling's exchanges in a world step
     * @param problem   why there is no physics, or an empty string
     */
    record Report(double time, double height, double expected, double speed, double tilt, double lift, double weight,
                  double density, double keepingUp, double stepMs, int exchanges, String problem) {

        static final Report NONE = new Report(0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, "");
    }

    /** A key or a button of the transport. An edge. */
    static final Topic<Press> PRESS_TOPIC = Topic.edge(Press.class);

    record Press(Act act) {
    }

    enum Act { PAUSE, RESET }
}
