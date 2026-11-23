package dev.vexelray.sim.fluid.gui;

import dev.supirvast.vastir.build.Body;
import dev.supirvast.vastir.core.AtomicOp;
import dev.supirvast.vastir.core.Buffer;
import dev.supirvast.vastir.core.Expr;
import dev.supirvast.vastir.core.Function;
import dev.supirvast.vastir.core.LocalVar;
import dev.supirvast.vastir.type.Type;

import java.util.List;

import static dev.supirvast.vastir.build.Body.F32;
import static dev.supirvast.vastir.build.Body.I32;
import static dev.supirvast.vastir.build.Body.add;
import static dev.supirvast.vastir.build.Body.and;
import static dev.supirvast.vastir.build.Body.eq;
import static dev.supirvast.vastir.build.Body.f;
import static dev.supirvast.vastir.build.Body.gt;
import static dev.supirvast.vastir.build.Body.i;
import static dev.supirvast.vastir.build.Body.load;
import static dev.supirvast.vastir.build.Body.lt;
import static dev.supirvast.vastir.build.Body.mul;
import static dev.supirvast.vastir.build.Body.v;

/**
 * The spray: the fluid's own particles where the water's surface does not draw them, thrown clear of it as drops. The
 * march draws the water where the grid's smoothed mass is half of rest or more ({@link SurfaceTechnique}), so a
 * particle flung from a wave, alone or with a few others, carries too little mass to show: its flight up and back is
 * invisible, and only the ripple where it lands is seen. Each step the particles where that mass is under
 * {@link #THIN} of rest are listed here, as drops: where each is, its radius as its own volume of water makes a ball,
 * and how it moves, for the drawing to streak it ({@link BubbleTechnique}). Nothing is simulated here; the drops are the
 * simulation's particles, and they fall and land as it moves them.
 *
 * <p>The list is kept after the bubbles in the step's feed: {@link #HEADER} words, then {@link #SHOWN} a drop, up to
 * {@link #CAP}; a slot past the last drop has a radius of zero. More than {@code CAP} drops in a step, and the rest are
 * not shown.
 */
final class Drops {

    /** The most drops a step shows. */
    static final int CAP = 8192;
    static final int HEADER = 4;
    /** Words a drop: {@code x, y, z}, its radius, all in nodes; {@code u, v, w} in nodes a second; one spare. */
    static final int SHOWN = 8;
    static final int RADIUS = 3;

    /**
     * The share of rest mass, smoothed as the march's grid is, under which a particle is a drop: half the surface's
     * threshold, so a particle just under the surface of still water, where the mass falls through the threshold
     * across a node, is not one, and a lone particle, a few hundredths, or a small clutch of them, is.
     */
    static final double THIN = 0.25;

    private Drops() {
    }

    /** The words the drops take in the feed. */
    static int words() {
        return HEADER + SHOWN * CAP;
    }

    /**
     * One invocation a slot: its radius zeroed, so it draws nothing unless a drop is listed in it this step; and the
     * first zeroes the count. Bindings: {@code shown} (0), {@code count} (1).
     */
    static Function clear(int offset) {
        Buffer shown = new Buffer("shown", 0, F32);
        Buffer count = new Buffer("count", 1, I32);
        Body b = new Body();
        LocalVar s = b.let("s", new Expr.InvocationId());
        b.when(lt(v(s), i(CAP)), t -> {
            t.when(eq(v(s), i(0)), u -> u.store(count, i(0), i(0)));
            t.store(shown, add(i(offset + HEADER + RADIUS), mul(v(s), i(SHOWN))), f(0));
        });
        return new Function("dropsClear", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /**
     * One invocation a particle: a particle with mass where the smoothed grid holds under {@link #THIN} of rest is
     * listed, while there is room. Its radius is the ball its mass of water makes, {@code ∛(3m / 4π·rest)} nodes, since a
     * node of rest fluid is a node's volume. Bindings: {@code blurred} (0), the march's smoothed mass; {@code shown}
     * (1); {@code count} (2); the particles' {@code x, y, z, u, v, w, m} (3–9), as {@link Bubbles.Source} has them.
     */
    static Function collect(int nx, int ny, int nz, int particles, double restMass, int offset) {
        Buffer blurred = new Buffer("blurred", 0, F32);
        Buffer shown = new Buffer("shown", 1, F32);
        Buffer count = new Buffer("count", 2, I32);
        Buffer[] p = new Buffer[Bubbles.PARTICLE.length];
        for (int k = 0; k < p.length; k++) {
            p[k] = new Buffer(Bubbles.PARTICLE[k], 3 + k, F32);
        }
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(and(lt(v(c), i(particles)), gt(load(p[6], v(c)), f(0))), t -> {
            LocalVar x = t.let("x", load(p[0], v(c)));
            LocalVar y = t.let("y", load(p[1], v(c)));
            LocalVar z = t.let("z", load(p[2], v(c)));
            Expr there = Bubbles.trilinear(t, "m", blurred, v(x), v(y), v(z), nx, ny, nz);
            t.when(lt(there, f(THIN * restMass)), s -> {
                LocalVar taken = s.fetchAtomic("taken", AtomicOp.ADD, count, i(0), i(1));
                s.when(lt(v(taken), i(CAP)), u -> {
                    LocalVar base = u.let("base", add(i(offset + HEADER), mul(v(taken), i(SHOWN))));
                    u.store(shown, v(base), v(x));
                    u.store(shown, add(v(base), i(1)), v(y));
                    u.store(shown, add(v(base), i(2)), v(z));
                    u.store(shown, add(v(base), i(RADIUS)), Expr.MathCall.pow(
                            mul(load(p[6], v(c)), f(3 / (4 * Math.PI * restMass))), f(1.0 / 3)));
                    for (int k = 0; k < 3; k++) {
                        u.store(shown, add(v(base), i(4 + k)), load(p[3 + k], v(c)));
                    }
                });
            });
        });
        return new Function("dropsCollect", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /** The radius a particle of mass {@code m} makes as a ball, in nodes, against a node's {@code restMass}. */
    static double radius(double m, double restMass) {
        return Math.cbrt(3 * m / (4 * Math.PI * restMass));
    }

}
