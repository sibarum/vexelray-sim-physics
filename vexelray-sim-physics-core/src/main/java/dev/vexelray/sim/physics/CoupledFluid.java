package dev.vexelray.sim.physics;

import dev.vexelray.sim.core.coupling.Load;
import dev.vexelray.sim.core.coupling.Solid;

/**
 * A fluid as a {@link Coupling} runs it: in steps of its own length, a solid held in it, and what it did to that solid
 * told back. The fluid's half of the boundary contract (sim-core's {@link Solid} and {@link Load}), in the contract's
 * units; whatever the fluid works in inside is the implementation's to convert.
 *
 * <p>One thread's, as the fluid is: the coupling calls it from the thread that runs both.
 */
public interface CoupledFluid {

    /** The length of the fluid's own step, in seconds: an interval of the coupling is a whole number of them. */
    double step();

    /** Where the solid is and how it moves, for the steps that follow, until it is told again. */
    void solid(Solid solid);

    /** Runs {@code steps} of the fluid's steps, with the solid held where it was last told. */
    void advance(int steps);

    /**
     * What the fluid did to {@code solid} over the steps since the last call, which ran {@code seconds}: the force on it
     * and the torque about its centre, each the impulse over the interval's length.
     */
    Load load(Solid solid, double seconds);
}
