package dev.vexelray.sim.fluid.gui;

/**
 * What spray does to light, as the formulas the spray's drawing is built from ({@link Spray}, {@link SprayTechnique})
 * and its tests check: spray is a cloud of drops far smaller than the eye resolves, seen as a fog, not as drops.
 *
 * <h2>The model</h2>
 *
 * <ul>
 *   <li><b>How much it hides.</b> A volume fraction {@code φ} of water as drops of radius {@code r} blocks light at
 *       {@code β = (3Q/4)·φ/r} a metre ({@link #extinction}): {@code φ/r} is the drops' cross-section per volume, and
 *       {@code Q} how many times its own cross-section a drop takes out of a picture. Light through a length {@code L}
 *       of it is {@code e^(−βL)}, Beer–Lambert.</li>
 *   <li><b>{@code Q}, between 1 and 2</b> ({@link #efficiency}). A drop thousands of wavelengths across stops twice its
 *       cross-section: once by meeting it and once more by diffraction round its rim, the extinction paradox. The
 *       diffracted half leaves within about {@code 0.61λ/r} of straight on. When that is narrower than a pixel it
 *       lands in the pixel it was headed for and nothing is lost from the picture; when wider, it is lost. So
 *       {@code Q = 1 + θd²/(θd² + θp²)}, from 1 for a millimetre drop to 2 for fog's ten microns. The real answer is
 *       inside the bracket; the blend is a smooth guess at where.</li>
 *   <li><b>How big the drops are.</b> Not simulated: a particle is a quarter of a millilitre, which a splash breaks
 *       into thousands. {@link #DROP} by default, a splash's half millimetre, but never smaller than the energy allows
 *       ({@link #smallestDrop}): breaking water of speed {@code v} into drops of radius {@code r} costs surface energy
 *       {@code 3σV/r}, which cannot be more than its kinetic {@code ½ρVv²}, so {@code r ≥ 6σ/(ρv²)}. That bounds how
 *       dense spray can look from above, {@code β ≤ Qφρv²/(8σ)}; drops over {@link #LARGEST} tear apart in air, as
 *       rain does, which bounds it from below.</li>
 *   <li><b>Where the light goes.</b> Nearly all of it is scattered, none absorbed: water takes {@code 0.45} a metre of
 *       red, so a millimetre drop keeps {@link #albedo} over 99.9%. Grey, as drops this size bend every colour alike.
 *       Mostly forward, as Henyey–Greenstein's {@link #phase} with {@link #FORWARD}, the geometric part of a large
 *       drop's scattering, the diffracted part being counted in {@code Q} above.</li>
 * </ul>
 */
final class SprayOptics {

    /** The middle of what the eye sees, in metres. */
    static final double WAVELENGTH = 550e-9;

    /** How wide a pixel is seen, in radians: about the coupled demo's at its first distance. */
    static final double PIXEL = 1e-3;

    /** The drops' radius, in metres, unless the energy says larger ({@link #dropRadius}): a splash's. */
    static final double DROP = 0.5e-3;

    /** The largest a drop holds together falling through air, in metres; rain's. */
    static final double LARGEST = 4.5e-3;

    /** How much forward the drops' geometric scattering leans: its mean cosine, about a large water drop's. */
    static final double FORWARD = 0.74;

    static final double SIGMA = 0.072;
    static final double RHO = 1000;

    /** Water's absorption of red, a metre: the colour it takes most of. */
    static final double RED_ABSORPTION = 0.45;

    /** Koschmieder's: the distance at which a dark thing fades to 2% contrast is this over {@code β}. */
    static final double KOSCHMIEDER = -Math.log(0.02);

    private SprayOptics() {
    }

    /** {@code Q}: how many times its cross-section a drop of {@code radius} metres takes from a pixel {@code pixel} wide. */
    static double efficiency(double radius, double pixel) {
        double spread = 0.61 * WAVELENGTH / radius;
        return 1 + spread * spread / (spread * spread + pixel * pixel);
    }

    /** {@code β}, a metre: a volume fraction {@code φ} of drops of {@code radius} metres, each stopping {@code q}. */
    static double extinction(double fraction, double radius, double q) {
        return 0.75 * q * fraction / radius;
    }

    /** The smallest drops water at {@code speed} m/s can be broken into, in metres: {@code 6σ/(ρv²)}. */
    static double smallestDrop(double speed) {
        return 6 * SIGMA / (RHO * speed * speed);
    }

    /** The drops spray at {@code speed} m/s is taken to be: {@link #DROP}, or the smallest the energy allows. */
    static double dropRadius(double speed) {
        return Math.max(DROP, smallestDrop(Math.max(speed, 1e-6)));
    }

    /** The most {@code β} can be, a metre, for a fraction {@code φ} at {@code speed}: the drops the energy allows. */
    static double mostExtinction(double fraction, double speed, double q) {
        return q * fraction * RHO * speed * speed / (8 * SIGMA);
    }

    /** The share of the light a drop of {@code radius} metres scatters rather than absorbs: its mean chord of red. */
    static double albedo(double radius) {
        return Math.exp(-RED_ABSORPTION * 4 * radius / 3);
    }

    /** Henyey–Greenstein's phase function, a steradian: the share scattered at {@code cos} from straight on. */
    static double phase(double g, double cos) {
        double d = 1 + g * g - 2 * g * cos;
        return (1 - g * g) / (4 * Math.PI * d * Math.sqrt(d));
    }

    /** Kunkel's (1984) fit to fog's extinction, a metre, from its liquid water in grams a cubic metre. */
    static double kunkel(double grams) {
        return 144.7e-3 * Math.pow(grams, 0.88);
    }
}
