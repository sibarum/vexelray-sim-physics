package dev.vexelray.sim.physics;

import dev.vexelray.sim.core.coupling.Load;
import dev.vexelray.sim.core.coupling.Solid;

/**
 * Rigid bodies as a {@link Coupling} runs them: each says where it is and how it moves, takes a load from outside, and
 * runs an interval with it on. The bodies' half of the boundary contract (sim-core's {@link Solid} and {@link Load}),
 * in the contract's units. Gravity, contact and everything else that is the bodies' own stay theirs.
 *
 * <p>One thread's, as the bodies are: the coupling calls them from the thread that runs both.
 */
public interface CoupledBodies {

    /** {@code body} as a fluid sees it, now. */
    Solid solid(int body);

    /** A force and torque from outside on {@code body}, for the intervals that follow, until it is told again. */
    void load(int body, Load load);

    /**
     * Runs {@code seconds}, every body with the load it was last told. The coupling asks for the same interval every time,
     * so an implementation may size its step to it once.
     */
    void advance(double seconds);
}
