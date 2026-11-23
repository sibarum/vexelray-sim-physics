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
import static dev.supirvast.vastir.build.Body.clamp;
import static dev.supirvast.vastir.build.Body.div;
import static dev.supirvast.vastir.build.Body.eq;
import static dev.supirvast.vastir.build.Body.f;
import static dev.supirvast.vastir.build.Body.floor;
import static dev.supirvast.vastir.build.Body.gt;
import static dev.supirvast.vastir.build.Body.i;
import static dev.supirvast.vastir.build.Body.load;
import static dev.supirvast.vastir.build.Body.lt;
import static dev.supirvast.vastir.build.Body.max;
import static dev.supirvast.vastir.build.Body.mix;
import static dev.supirvast.vastir.build.Body.mul;
import static dev.supirvast.vastir.build.Body.neg;
import static dev.supirvast.vastir.build.Body.sqrt;
import static dev.supirvast.vastir.build.Body.sub;
import static dev.supirvast.vastir.build.Body.toFloat;
import static dev.supirvast.vastir.build.Body.toInt;
import static dev.supirvast.vastir.build.Body.v;

/**
 * The spray, as a fog: the fluid's particles thrown clear of the water, gathered each step onto the grid as how much
 * they hide and which way they fly, for {@link SprayTechnique} to draw as the semi-transparent, diffuse layer spray is
 * seen as. The light's side of it is {@link SprayOptics}; this is where it meets the particles and the shaders.
 *
 * <h2>Which particles</h2>
 *
 * <p>A particle where the grid's smoothed mass, the march's, is under {@link #THIN} of rest: the surface does not draw
 * the water there, so it is thrown clear. Half the surface's threshold, so the particles just under a still surface,
 * where the mass falls through the threshold across a node, are not spray; a lone particle, a few hundredths, is.
 *
 * <h2>What is kept</h2>
 *
 * <p>A node's four words: {@code β}, how much the spray there hides, a node of path, the sum of each particle's
 * {@code (3Q/4)·V/r} spread over the eight nodes around it, its volume {@code V} as broken into drops of radius
 * {@code r} ({@link SprayOptics#dropRadius} at its speed); and {@code β} times its velocity, in nodes a second, which
 * divided by {@code β} is the spray's velocity there. Kept so, two sprays crossing do not cancel: what hides is summed,
 * never what moves. Summed on the device in fixed point ({@link #SCALE}, {@link #MOTION_SCALE}), as atomics on
 * integers, then turned to floats in the feed after the bubbles: {@link #HEADER} words, the first the number of
 * particles that were spray, then the nodes.
 */
final class Spray {

    /** The share of rest mass, smoothed as the march's grid is, under which a particle is spray. */
    static final double THIN = 0.25;

    static final int HEADER = 4;
    /** Words a node: {@code β}, then {@code β} times the velocity. */
    static final int CHANNELS = 4;

    /** Fixed point for {@code β}: a part in this many of a node's. */
    static final double SCALE = 4096;
    /** For {@code β} times the velocity, which is a few hundred times larger. */
    static final double MOTION_SCALE = 256;

    /** The sky's light on spray from all round, linear: its blue above and the pool's light below, about half each. */
    static final double[] SKY = {0.27, 0.39, 0.49};

    private Spray() {
    }

    /** The words the spray takes in the feed, over a grid of {@code nodes}. */
    static int words(int nodes) {
        return HEADER + CHANNELS * nodes;
    }

    /**
     * One invocation a particle: one that is spray adds its {@code β} and {@code β}·velocity to the eight nodes round
     * it, trilinear, and counts itself. Bindings: {@code blurred} (0), the march's smoothed mass; {@code sums} (1),
     * {@code CHANNELS} integers a node then the count; {@code bubbleParams} (2), whose second word is the metres a node;
     * the particles' {@code x, y, z, u, v, w, m} (3–9).
     */
    static Function splat(int nx, int ny, int nz, int particles, double restMass) {
        Buffer blurred = new Buffer("blurred", 0, F32);
        Buffer sums = new Buffer("sums", 1, I32);
        Buffer param = new Buffer("bubbleParams", 2, F32);
        Buffer[] p = new Buffer[Bubbles.PARTICLE.length];
        for (int k = 0; k < p.length; k++) {
            p[k] = new Buffer(Bubbles.PARTICLE[k], 3 + k, F32);
        }
        int nodes = nx * ny * nz;
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(and(lt(v(c), i(particles)), gt(load(p[6], v(c)), f(0))), t -> {
            LocalVar x = t.let("x", load(p[0], v(c)));
            LocalVar y = t.let("y", load(p[1], v(c)));
            LocalVar z = t.let("z", load(p[2], v(c)));
            Expr there = Bubbles.trilinear(t, "m", blurred, v(x), v(y), v(z), nx, ny, nz);
            t.when(lt(there, f(THIN * restMass)), s -> {
                LocalVar metres = s.let("metres", load(param, i(1)));
                LocalVar[] u = new LocalVar[3];
                for (int k = 0; k < 3; k++) {
                    u[k] = s.let("u" + k, load(p[3 + k], v(c)));
                }
                LocalVar speed = s.let("speed", mul(sqrt(add(add(mul(v(u[0]), v(u[0])), mul(v(u[1]), v(u[1]))),
                        mul(v(u[2]), v(u[2])))), v(metres)));
                // Its drops: the default, or the smallest its energy allows (SprayOptics.dropRadius), in metres.
                LocalVar drop = s.let("drop", max(f(SprayOptics.DROP), div(f(6 * SprayOptics.SIGMA / SprayOptics.RHO),
                        max(mul(v(speed), v(speed)), f(1e-12)))));
                // How much of its own cross-section each stops (SprayOptics.efficiency).
                LocalVar spread = s.let("spread", div(f(0.61 * SprayOptics.WAVELENGTH), v(drop)));
                LocalVar s2 = s.let("s2", mul(v(spread), v(spread)));
                LocalVar q = s.let("q", add(f(1), div(v(s2), add(v(s2), f(SprayOptics.PIXEL * SprayOptics.PIXEL)))));
                // (3Q/4)·V/r, in nodes: its volume in nodes' over its drops' radius in nodes.
                LocalVar beta = s.let("beta", mul(mul(f(0.75), v(q)),
                        div(div(load(p[6], v(c)), f(restMass)), div(v(drop), v(metres)))));
                s.fetchAtomic("counted", AtomicOp.ADD, sums, i(CHANNELS * nodes), i(1));
                LocalVar cx = s.let("cx", clamp(v(x), f(0), f(nx - 1.001)));
                LocalVar cy = s.let("cy", clamp(v(y), f(0), f(ny - 1.001)));
                LocalVar cz = s.let("cz", clamp(v(z), f(0), f(nz - 1.001)));
                LocalVar x0 = s.let("x0", floor(v(cx)));
                LocalVar y0 = s.let("y0", floor(v(cy)));
                LocalVar z0 = s.let("z0", floor(v(cz)));
                LocalVar tx = s.let("tx", sub(v(cx), v(x0)));
                LocalVar ty = s.let("ty", sub(v(cy), v(y0)));
                LocalVar tz = s.let("tz", sub(v(cz), v(z0)));
                for (int a = 0; a < 8; a++) {
                    int ax = a & 1;
                    int ay = (a >> 1) & 1;
                    int az = (a >> 2) & 1;
                    Expr w = mul(mul(ax == 1 ? v(tx) : sub(f(1), v(tx)), ay == 1 ? v(ty) : sub(f(1), v(ty))),
                            az == 1 ? v(tz) : sub(f(1), v(tz)));
                    LocalVar share = s.let("share" + a, mul(w, v(beta)));
                    LocalVar node = s.let("node" + a, toInt(add(mul(add(mul(add(v(z0), f(az)), f(ny)),
                            add(v(y0), f(ay))), f(nx)), add(v(x0), f(ax)))));
                    LocalVar at = s.let("at" + a, mul(v(node), i(CHANNELS)));
                    s.fetchAtomic("added" + a, AtomicOp.ADD, sums, v(at), toInt(mul(v(share), f(SCALE))));
                    for (int k = 0; k < 3; k++) {
                        s.fetchAtomic("moved" + a + k, AtomicOp.ADD, sums, add(v(at), i(1 + k)),
                                toInt(mul(mul(v(share), v(u[k])), f(MOTION_SCALE))));
                    }
                }
            });
        });
        return new Function("spraySplat", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /**
     * One invocation a word of {@code sums}: turned to a float in the feed after {@code offset} words, and zeroed for
     * the next step. The last, the count, goes to the header's first word. Dispatched over
     * {@code CHANNELS·nodes + 1}. Bindings: {@code sums} (0), {@code shown} (1).
     */
    static Function resolve(int nodes, int offset) {
        Buffer sums = new Buffer("sums", 0, I32);
        Buffer shown = new Buffer("shown", 1, F32);
        Body b = new Body();
        LocalVar s = b.let("s", new Expr.InvocationId());
        b.when(lt(v(s), i(CHANNELS * nodes)), t -> {
            LocalVar scale = t.let("scale", f(1 / MOTION_SCALE));
            t.when(eq(Body.mod(v(s), i(CHANNELS)), i(0)), u -> u.set(scale, f(1 / SCALE)));
            t.store(shown, add(i(offset + HEADER), v(s)), mul(toFloat(load(sums, v(s))), v(scale)));
            t.store(sums, v(s), i(0));
        });
        b.when(eq(v(s), i(CHANNELS * nodes)), t -> {
            t.store(shown, i(offset), toFloat(load(sums, v(s))));
            t.store(sums, v(s), i(0));
        });
        return new Function("sprayResolve", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /**
     * One slab of spray along a line of sight, as the drawing lays it over what is behind: {@code c·α + under·(1 − α)}.
     * At {@code p} (nodes), seen along {@code d} (unit, toward the slab from the eye), {@code length} nodes deep: how
     * much it hides, {@code α = 1 − e^(−β·length)}, and the light it sends toward the eye, linear: the sun's, scattered
     * by {@link SprayOptics#phase}, where {@code lit} (1 or 0) says it reaches; and the sky's from all round
     * ({@link #SKY}). {@code β} is the spray's over {@code shutter} seconds of its flight, sampled where it was then and
     * where it will be, so a fast spray is streaked along its way as an eye or a camera sees it. Outside the grid,
     * none.
     *
     * @param fog where the spray's nodes begin in {@code feed}, after its header
     * @return the light's red, green, blue, then {@code α}
     */
    static Expr[] slab(Body b, String name, Buffer feed, int fog, int nx, int ny, int nz, Expr[] p, Expr[] d,
                       Expr length, Expr[] sun, Expr lit, double[] sunColour, double shutter) {
        Expr[] here = sample(b, name + "c", feed, fog, nx, ny, nz, p, CHANNELS);
        LocalVar beta = b.let(name + "beta", here[0]);
        LocalVar[] u = new LocalVar[3];
        for (int k = 0; k < 3; k++) {
            u[k] = b.let(name + "u" + k, div(here[1 + k], max(v(beta), f(1e-9))));
        }
        // Over the exposure, centred: where the spray here was half a shutter ago, and will be half a shutter on.
        Expr[] before = new Expr[3];
        Expr[] after = new Expr[3];
        for (int k = 0; k < 3; k++) {
            before[k] = add(p[k], mul(v(u[k]), f(shutter / 2)));
            after[k] = sub(p[k], mul(v(u[k]), f(shutter / 2)));
        }
        Expr was = sample(b, name + "b", feed, fog, nx, ny, nz, before, 1)[0];
        Expr will = sample(b, name + "a", feed, fog, nx, ny, nz, after, 1)[0];
        LocalVar seen = b.let(name + "seen", div(add(add(v(beta), was), will), f(3)));
        Expr outside = Body.or(Body.or(Body.or(lt(p[0], f(0)), gt(p[0], f(nx - 1))),
                Body.or(lt(p[1], f(0)), gt(p[1], f(ny - 1)))), Body.or(lt(p[2], f(0)), gt(p[2], f(nz - 1))));
        b.when(outside, t -> t.set(seen, f(0)));
        LocalVar alpha = b.let(name + "alpha", sub(f(1), Expr.MathCall.exp(neg(mul(v(seen), length)))));
        // The sun's light scattered toward the eye: at cos θ = sun · d, forward when looking toward it.
        LocalVar cos = b.let(name + "cos", add(add(mul(sun[0], d[0]), mul(sun[1], d[1])), mul(sun[2], d[2])));
        double g = SprayOptics.FORWARD;
        LocalVar lean = b.let(name + "lean", sub(f(1 + g * g), mul(f(2 * g), v(cos))));
        LocalVar phase = b.let(name + "phase", div(f((1 - g * g) / (4 * Math.PI)), mul(v(lean), sqrt(v(lean)))));
        Expr[] out = new Expr[4];
        for (int k = 0; k < 3; k++) {
            out[k] = v(b.let(name + "light" + k, add(mul(mul(f(sunColour[k]), v(phase)), lit), f(SKY[k]))));
        }
        out[3] = v(alpha);
        return out;
    }

    /** The first {@code channels} of the spray's nodes at {@code p}, trilinear, the point held inside the grid. */
    static Expr[] sample(Body b, String name, Buffer feed, int fog, int nx, int ny, int nz, Expr[] p, int channels) {
        LocalVar cx = b.let(name + "cx", clamp(p[0], f(0), f(nx - 1.001)));
        LocalVar cy = b.let(name + "cy", clamp(p[1], f(0), f(ny - 1.001)));
        LocalVar cz = b.let(name + "cz", clamp(p[2], f(0), f(nz - 1.001)));
        LocalVar x0 = b.let(name + "x0", floor(v(cx)));
        LocalVar y0 = b.let(name + "y0", floor(v(cy)));
        LocalVar z0 = b.let(name + "z0", floor(v(cz)));
        LocalVar tx = b.let(name + "tx", sub(v(cx), v(x0)));
        LocalVar ty = b.let(name + "ty", sub(v(cy), v(y0)));
        LocalVar tz = b.let(name + "tz", sub(v(cz), v(z0)));
        LocalVar base = b.let(name + "base", toInt(add(mul(add(mul(v(z0), f(ny)), v(y0)), f(nx)), v(x0))));
        int[] step = {1, nx, nx * ny};
        Expr[] out = new Expr[channels];
        for (int k = 0; k < channels; k++) {
            Expr[][][] corner = new Expr[2][2][2];
            for (int a = 0; a < 8; a++) {
                int ax = a & 1;
                int ay = (a >> 1) & 1;
                int az = (a >> 2) & 1;
                Expr node = add(v(base), i(ax * step[0] + ay * step[1] + az * step[2]));
                corner[ax][ay][az] = load(feed, add(i(fog + k), mul(node, i(CHANNELS))));
            }
            Expr[][] alongX = new Expr[2][2];
            for (int ay = 0; ay < 2; ay++) {
                for (int az = 0; az < 2; az++) {
                    alongX[ay][az] = mix(corner[0][ay][az], corner[1][ay][az], v(tx));
                }
            }
            Expr alongY0 = mix(alongX[0][0], alongX[1][0], v(ty));
            Expr alongY1 = mix(alongX[0][1], alongX[1][1], v(ty));
            out[k] = v(b.let(name + "ch" + k, mix(alongY0, alongY1, v(tz))));
        }
        return out;
    }
}
