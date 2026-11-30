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
import static dev.supirvast.vastir.build.Body.div;
import static dev.supirvast.vastir.build.Body.eq;
import static dev.supirvast.vastir.build.Body.f;
import static dev.supirvast.vastir.build.Body.gt;
import static dev.supirvast.vastir.build.Body.i;
import static dev.supirvast.vastir.build.Body.load;
import static dev.supirvast.vastir.build.Body.lt;
import static dev.supirvast.vastir.build.Body.mul;
import static dev.supirvast.vastir.build.Body.toFloat;
import static dev.supirvast.vastir.build.Body.v;

/**
 * Water thrown clear, as it is shown: the fluid's parcels ({@code Sizes}' {@code pm}, {@code drop}, {@code spread}), each
 * a slot standing for many drops of one radius, gathered each time the light is worked out ({@link Caustics}) and kept
 * after the bubbles in the same buffer, so the picture's spray and its surface are of one step. {@link SprayTechnique}
 * draws them.
 *
 * <h2>Where</h2>
 *
 * After the bubbles ({@link Bubbles#words}): {@link #HEADER} words, the first the number of entries as a float, then
 * {@link #SHOWN} words an entry: {@code x, y, z} in nodes, the parcel's spread in nodes, its drops' radius in metres
 * (zero for an empty entry), how many drops it stands for, and the fluid's slot it is, which a drawing seeds its drops'
 * places from so they keep them from one step to the next. Entries are taken in no order; past {@code cap} parcels, the
 * rest are not shown.
 */
public final class Spray {

    /** How many parcels are shown at most. A box dropped into the coupled demo throws a few dozen at once. */
    public static final int CAP = 2048;

    /** The words before the entries: their number, then padding to a whole four. */
    static final int HEADER = 4;

    /** The words an entry takes. */
    static final int SHOWN = 8;

    /** Where in an entry each word is. */
    static final int SPREAD = 3;
    static final int DROP = 4;
    static final int DROPS = 5;
    static final int SLOT = 6;

    /** The names the fluid's buffers are bound by, in {@link Source#buffers} order. */
    static final String[] PARCEL = {"x", "y", "z", "pm", "drop", "spread"};

    private Spray() {
    }

    /** The words {@code cap} entries take after the bubbles: none for none. */
    public static int words(int cap) {
        return cap > 0 ? HEADER + SHOWN * cap : 0;
    }

    /**
     * The fluid's parcels, its own buffers, read where they are.
     *
     * @param x,y,z     where each slot is, in nodes
     * @param pm        a parcel's mass, zero for a slot that is not one
     * @param drop      its drops' radius, in metres
     * @param spread    how far its drops have spread, in nodes
     * @param particles how many slots
     * @param cap       how many parcels to show at most
     */
    public record Source(ResidentBuffer x, ResidentBuffer y, ResidentBuffer z, ResidentBuffer pm, ResidentBuffer drop,
                         ResidentBuffer spread, int particles, int cap) {

        public Source {
            if (cap <= 0) {
                throw new IllegalArgumentException("a spray shows at least one parcel: " + cap);
            }
        }

        List<ResidentBuffer> buffers() {
            return List.of(x, y, z, pm, drop, spread);
        }
    }

    /** How many drops of radius {@code drop} metres a parcel of {@code mass} holds, a node's rest mass and spacing given. */
    public static double drops(double mass, double drop, double restMass, double metres) {
        return mass / restMass * metres * metres * metres / (4 / 3.0 * Math.PI * drop * drop * drop);
    }

    /**
     * One invocation an entry: every entry emptied, after {@code offset} words of {@code shown}, the count in the
     * header, and the counter zeroed. Bindings: {@code shown} (0), {@code counter} (1).
     */
    static Function clear(int cap, int offset) {
        Buffer shown = new Buffer("shown", 0, F32);
        Buffer counter = new Buffer("counter", 1, I32);
        Body b = new Body();
        LocalVar s = b.let("s", new Expr.InvocationId());
        b.when(lt(v(s), i(cap)), t -> {
            t.when(eq(v(s), i(0)), u -> {
                u.store(shown, i(offset), f(cap));
                u.store(counter, i(0), i(0));
            });
            LocalVar to = t.let("to", add(i(offset + HEADER), mul(v(s), i(SHOWN))));
            for (int k = 0; k < SHOWN; k++) {
                t.store(shown, add(v(to), i(k)), f(0));
            }
        });
        return new Function("sprayClear", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /**
     * One invocation a fluid slot: a parcel takes the next entry, while there are any, and writes itself there. Bindings:
     * the fluid's {@link #PARCEL} buffers (0–5), {@code shown} (6), {@code counter} (7), {@code sprayParams} (8): a node's
     * spacing in metres.
     *
     * @param restMass a node's rest mass, in the fluid's units
     */
    static Function gather(int cap, int offset, double restMass) {
        Buffer[] fluid = new Buffer[PARCEL.length];
        for (int k = 0; k < PARCEL.length; k++) {
            fluid[k] = new Buffer(PARCEL[k], k, F32);
        }
        Buffer shown = new Buffer("shown", PARCEL.length, F32);
        Buffer counter = new Buffer("counter", PARCEL.length + 1, I32);
        Buffer params = new Buffer("sprayParams", PARCEL.length + 2, F32);
        Body b = new Body();
        LocalVar p = b.let("p", new Expr.InvocationId());
        b.when(lt(v(p), new Expr.InvocationCount()), t -> {
            LocalVar pm = t.let("pm", load(fluid[3], v(p)));
            LocalVar drop = t.let("drop", load(fluid[4], v(p)));
            t.when(and(gt(v(pm), f(0)), gt(v(drop), f(0))), u -> {
                LocalVar k = u.fetchAtomic("k", AtomicOp.ADD, counter, i(0), i(1));
                u.when(lt(v(k), i(cap)), w -> {
                    LocalVar to = w.let("to", add(i(offset + HEADER), mul(v(k), i(SHOWN))));
                    for (int a = 0; a < 3; a++) {
                        w.store(shown, add(v(to), i(a)), load(fluid[a], v(p)));
                    }
                    w.store(shown, add(v(to), i(SPREAD)), load(fluid[5], v(p)));
                    w.store(shown, add(v(to), i(DROP)), v(drop));
                    // The parcel's volume over a drop's.
                    LocalVar ball = w.let("ball", mul(mul(mul(f(4 / 3.0 * Math.PI), v(drop)), v(drop)), v(drop)));
                    LocalVar metres = w.let("metres", load(params, i(0)));
                    w.store(shown, add(v(to), i(DROPS)), div(mul(mul(mul(div(v(pm), f(restMass)), v(metres)), v(metres)),
                            v(metres)), v(ball)));
                    w.store(shown, add(v(to), i(SLOT)), toFloat(v(p)));
                });
            });
        });
        return new Function("sprayGather", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }
}
