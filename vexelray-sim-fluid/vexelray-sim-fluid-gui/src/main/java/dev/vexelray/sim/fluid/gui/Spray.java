package dev.vexelray.sim.fluid.gui;

import dev.supirvast.vastir.build.Body;
import dev.supirvast.vastir.core.AtomicOp;
import dev.supirvast.vastir.core.Buffer;
import dev.supirvast.vastir.core.Expr;
import dev.supirvast.vastir.core.Function;
import dev.supirvast.vastir.core.LocalVar;
import dev.supirvast.vastir.tools.ResidentBuffer;
import dev.supirvast.vastir.type.Type;

import java.util.List;

import static dev.supirvast.vastir.build.Body.F32;
import static dev.supirvast.vastir.build.Body.I32;
import static dev.supirvast.vastir.build.Body.add;
import static dev.supirvast.vastir.build.Body.and;
import static dev.supirvast.vastir.build.Body.f;
import static dev.supirvast.vastir.build.Body.floor;
import static dev.supirvast.vastir.build.Body.gt;
import static dev.supirvast.vastir.build.Body.i;
import static dev.supirvast.vastir.build.Body.load;
import static dev.supirvast.vastir.build.Body.lt;
import static dev.supirvast.vastir.build.Body.min;
import static dev.supirvast.vastir.build.Body.mix;
import static dev.supirvast.vastir.build.Body.mul;
import static dev.supirvast.vastir.build.Body.sqrt;
import static dev.supirvast.vastir.build.Body.sub;
import static dev.supirvast.vastir.build.Body.toFloat;
import static dev.supirvast.vastir.build.Body.toInt;
import static dev.supirvast.vastir.build.Body.v;

/**
 * The water thrown clear of the surface, as drops: the particles that are out where the grid is thin, picked on the
 * device each time the light is ({@link Caustics}), and kept after it in the same buffer, so a picture of the surface and
 * its spray are always of one step.
 *
 * <p>The surface is drawn from the grid's masses, smoothed once, where they cross half of rest. A few particles thrown
 * clear leave far less than that in the nodes around them, so they make no surface at all: a splash showed nothing
 * of what the solver threw. These are those particles, drawn as they are ({@link SprayTechnique}). No physics is
 * added; a drop is a particle of the step, where the step has it.
 *
 * <h2>Which</h2>
 *
 * A particle with mass whose place in the smoothed grid holds less than {@link #THIN} of rest, read trilinearly as the
 * march reads it: well outside the surface, since the surface is at half. A particle of a sheet too thin for the grid
 * to draw is spray too, which is what a thin sheet thrown up looks like at this grid's size.
 *
 * <h2>Where</h2>
 *
 * After the light ({@link Caustics#words}): {@link #HEADER} words, the first the number of drops as a float, then
 * {@link #DROP} words a drop, {@code x, y, z} in nodes and its speed in nodes a second, for as many as {@code cap}.
 * The rest of the slots hold whatever an earlier step left there and are not read.
 */
public final class Spray {

    /** How many drops are kept, at most: past it a step's spray is cut off, in no particular order. */
    public static final int CAP = 16384;

    /** The words before the drops: their number, then padding to a whole four. */
    static final int HEADER = 4;

    /** The words a drop takes: where, in nodes, and its speed. */
    static final int DROP = 4;

    /** The share of rest the smoothed grid holds at most where a particle is spray: well under the surface's half. */
    static final double THIN = 0.25;

    private Spray() {
    }

    /** The words the spray of {@code cap} drops takes after the light: none for none. */
    public static int words(int cap) {
        return cap > 0 ? HEADER + DROP * cap : 0;
    }

    /**
     * The particles the spray is picked from, the simulation's own buffers, read where they are.
     *
     * @param x,y,z     where each particle is, in nodes
     * @param u,v,w     how it moves, in nodes a second
     * @param m         its mass: a slot with none is empty
     * @param particles how many slots
     * @param cap       how many drops to keep at most
     */
    public record Source(ResidentBuffer x, ResidentBuffer y, ResidentBuffer z, ResidentBuffer u, ResidentBuffer v,
                         ResidentBuffer w, ResidentBuffer m, int particles, int cap) {

        List<ResidentBuffer> buffers() {
            return List.of(x, y, z, u, v, w, m);
        }
    }

    /** The names {@link #pick}'s particle buffers are bound by, at bindings 2 to 8, in {@link Source#buffers} order. */
    static final String[] PARTICLE = {"x", "y", "z", "u", "v", "w", "m"};

    /**
     * One invocation a particle: if it is spray, a slot taken from the counter and, if there is room, the drop written
     * there, after {@code offset} words of {@code shown}. Bindings: the smoothed grid {@code blurred} (0), the counter
     * (1), the particles ({@link #PARTICLE}, 2 to 8), {@code shown} (9).
     */
    static Function pick(int nx, int ny, int nz, int particles, int cap, double restMass, int offset) {
        Buffer grid = new Buffer("blurred", 0, F32);
        Buffer counter = new Buffer("counter", 1, I32);
        Buffer[] p = new Buffer[PARTICLE.length];
        for (int k = 0; k < p.length; k++) {
            p[k] = new Buffer(PARTICLE[k], 2 + k, F32);
        }
        Buffer shown = new Buffer("shown", 9, F32);
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(and(lt(v(c), i(particles)), gt(load(p[6], v(c)), f(0))), t -> {
            LocalVar x = t.let("x", Body.clamp(load(p[0], v(c)), f(0), f(nx - 1.001)));
            LocalVar y = t.let("y", Body.clamp(load(p[1], v(c)), f(0), f(ny - 1.001)));
            LocalVar z = t.let("z", Body.clamp(load(p[2], v(c)), f(0), f(nz - 1.001)));
            LocalVar x0 = t.let("x0", floor(v(x)));
            LocalVar y0 = t.let("y0", floor(v(y)));
            LocalVar z0 = t.let("z0", floor(v(z)));
            LocalVar tx = t.let("tx", sub(v(x), v(x0)));
            LocalVar ty = t.let("ty", sub(v(y), v(y0)));
            LocalVar tz = t.let("tz", sub(v(z), v(z0)));
            Expr[][][] node = new Expr[2][2][2];
            for (int a = 0; a < 2; a++) {
                for (int d = 0; d < 2; d++) {
                    for (int e = 0; e < 2; e++) {
                        Expr at = add(mul(add(mul(add(v(z0), f(e)), f(ny)), add(v(y0), f(d))), f(nx)),
                                add(v(x0), f(a)));
                        node[a][d][e] = load(grid, toInt(at));
                    }
                }
            }
            Expr mass = mix(
                    mix(mix(node[0][0][0], node[1][0][0], v(tx)), mix(node[0][1][0], node[1][1][0], v(tx)), v(ty)),
                    mix(mix(node[0][0][1], node[1][0][1], v(tx)), mix(node[0][1][1], node[1][1][1], v(tx)), v(ty)),
                    v(tz));
            t.when(lt(mass, f(THIN * restMass)), s -> {
                LocalVar slot = s.fetchAtomic("slot", AtomicOp.ADD, counter, i(0), i(1));
                s.when(lt(v(slot), i(cap)), r -> {
                    LocalVar base = r.let("base", add(i(offset + HEADER), mul(v(slot), i(DROP))));
                    Expr pu = load(p[3], v(c));
                    Expr pv = load(p[4], v(c));
                    Expr pw = load(p[5], v(c));
                    r.store(shown, v(base), load(p[0], v(c)));
                    r.store(shown, add(v(base), i(1)), load(p[1], v(c)));
                    r.store(shown, add(v(base), i(2)), load(p[2], v(c)));
                    r.store(shown, add(v(base), i(3)), sqrt(add(add(mul(pu, pu), mul(pv, pv)), mul(pw, pw))));
                });
            });
        });
        return new Function("sprayPick", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /**
     * One invocation: the number of drops kept, the counter held to the cap, written as a float at {@code offset} of
     * {@code shown}; and the counter set back to zero for the next run. Bindings: the counter (0), {@code shown} (1).
     */
    static Function publish(int cap, int offset) {
        Buffer counter = new Buffer("counter", 0, I32);
        Buffer shown = new Buffer("shown", 1, F32);
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(lt(v(c), i(1)), t -> {
            t.store(shown, i(offset), min(toFloat(load(counter, i(0))), f(cap)));
            t.store(counter, i(0), i(0));
        });
        return new Function("sprayPublish", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }
}
