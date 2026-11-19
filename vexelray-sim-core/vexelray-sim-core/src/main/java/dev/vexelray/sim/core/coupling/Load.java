package dev.vexelray.sim.core.coupling;

/**
 * What a fluid did to a {@link Solid} over an interval: the force on it and the torque about its centre, each the
 * impulse the fluid gave it over the interval, over the interval's length. The half of the boundary contract a fluid
 * gives back; a body takes it as a force from outside, applied over the same interval.
 *
 * <p>In newtons and newton-metres, in the world's frame, {@code y} up, as {@link Solid} is. Gravity on the body is the
 * body's own and is not in it: a body floating at rest has a load equal and opposite to its weight, and that load is
 * the weight of the fluid it displaces, which is Archimedes.
 *
 * <p>Deeply immutable, so it may cross between lanes as a message.
 *
 * @param fx the force, in newtons; likewise {@code fy} and {@code fz}
 * @param tx the torque about the solid's centre, in newton-metres; likewise {@code ty} and {@code tz}
 */
public record Load(double fx, double fy, double fz, double tx, double ty, double tz) {

    /** No force and no torque. */
    public static final Load NONE = new Load(0, 0, 0, 0, 0, 0);
}
