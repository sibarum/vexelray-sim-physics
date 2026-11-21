package dev.vexelray.sim.physics;

import dev.vexelray.sim.core.coupling.Load;
import dev.vexelray.sim.core.coupling.Solid;

/**
 * A fluid and a rigid body, coupled both ways through the boundary contract (sim-core's {@link Solid} and {@link Load}),
 * neither knowing the other.
 *
 * <h2>An interval</h2>
 *
 * Time goes in intervals of a whole number of the fluid's steps, as near as that comes to the exchange asked for. Each
 * runs one way round:
 *
 * <ol>
 *   <li>the body says where it is and how it moves ({@link CoupledBodies#solid});</li>
 *   <li>the fluid runs the interval with the solid held there, moving at that velocity ({@link CoupledFluid#solid},
 *       {@link CoupledFluid#advance}), and says what it did to it ({@link CoupledFluid#load});</li>
 *   <li>the body runs the interval with that load on it ({@link CoupledBodies#load}, {@link CoupledBodies#advance}).</li>
 * </ol>
 *
 * <p>The exchange is explicit: the fluid sees the body where it was when the interval began, and the body feels the
 * fluid's load of the interval just run. That is stable while the interval is short against how fast the body answers
 * the fluid: two milliseconds hold for boxes from a quarter to nine tenths of the water's density, which settle there as
 * they do at one ({@code FloatingBoxTest}); a lighter body still, whose
 * added mass of water is large against its own, may need it shorter.
 *
 * <p>One body for now, the one {@code body} names; the rest of the bodies run with whatever loads they were told.
 * One thread's, as both simulations are.
 */
public final class Coupling {

    private final CoupledFluid fluid;
    private final CoupledBodies bodies;
    private final int body;
    private final int steps;
    private final double interval;
    private long intervals;
    private Solid solid;
    private Load load = Load.NONE;

    /**
     * @param body     which of the bodies is in the fluid
     * @param exchange how often the two exchange a solid and a load, in seconds: rounded to a whole number of the
     *                 fluid's steps, at least one
     */
    public Coupling(CoupledFluid fluid, CoupledBodies bodies, int body, double exchange) {
        if (!(exchange > 0)) {
            throw new IllegalArgumentException("an exchange takes some time, got " + exchange);
        }
        this.fluid = fluid;
        this.bodies = bodies;
        this.body = body;
        this.steps = Math.max(1, (int) Math.round(exchange / fluid.step()));
        this.interval = steps * fluid.step();
    }

    /** The interval the two run between exchanges, in seconds: a whole number of the fluid's steps. */
    public double interval() {
        return interval;
    }

    /** The fluid's steps in an interval. */
    public int steps() {
        return steps;
    }

    /** Runs {@code count} intervals. */
    public void advance(int count) {
        for (int k = 0; k < count; k++) {
            solid = bodies.solid(body);
            fluid.solid(solid);
            fluid.advance(steps);
            load = fluid.load(solid, interval);
            bodies.load(body, load);
            bodies.advance(interval);
            intervals++;
        }
    }

    /** Runs as many intervals as fill {@code seconds}, rounded to the nearest; at least none. */
    public void run(double seconds) {
        advance((int) Math.max(0, Math.round(seconds / interval)));
    }

    /** The coupled time run, in seconds: the intervals run, each {@link #interval} long. */
    public double time() {
        return intervals * interval;
    }

    /** The body as the fluid last saw it, at the start of the last interval; null before the first. */
    public Solid solid() {
        return solid;
    }

    /** What the fluid did to the body over the last interval; none before the first. */
    public Load load() {
        return load;
    }
}
