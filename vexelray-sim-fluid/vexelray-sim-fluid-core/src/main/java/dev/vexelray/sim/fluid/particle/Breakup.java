package dev.vexelray.sim.fluid.particle;

/**
 * How finely flying water breaks: the radius of the drops a parcel of thrown water stands for, bounded by energy from
 * below and by air from above.
 *
 * <ul>
 *   <li><b>No smaller than the energy allows</b> ({@link #smallestDrop}): breaking water of speed {@code v} into drops of
 *       radius {@code r} costs surface energy {@code 3σV/r}, which cannot be more than its kinetic {@code ½ρVv²}, so
 *       {@code r ≥ 6σ/(ρv²)}.</li>
 *   <li><b>No larger than holds together</b> ({@link #LARGEST}): drops over rain's largest tear apart falling through
 *       air.</li>
 *   <li><b>Otherwise a splash's</b> ({@link #DROP}), half a millimetre.</li>
 * </ul>
 */
public final class Breakup {

    /** The drops' radius, in metres, unless the energy says larger ({@link #dropRadius}): a splash's. */
    public static final double DROP = 0.5e-3;

    /** The largest a drop holds together falling through air, in metres; rain's. */
    public static final double LARGEST = 4.5e-3;

    /** Water's surface tension against air, in newtons a metre. */
    public static final double SIGMA = 0.072;

    /** Water's density, in kilograms a cubic metre. */
    public static final double RHO = 1000;

    private Breakup() {
    }

    /** The smallest drops water at {@code speed} m/s can be broken into, in metres: {@code 6σ/(ρv²)}. */
    public static double smallestDrop(double speed) {
        return 6 * SIGMA / (RHO * speed * speed);
    }

    /** The drops water thrown at {@code speed} m/s is taken to be: {@link #DROP}, or the smallest the energy allows. */
    public static double dropRadius(double speed) {
        return Math.min(LARGEST, Math.max(DROP, smallestDrop(Math.max(speed, 1e-6))));
    }
}
