package dev.vexelray.sim.physics.gui;

import dev.supirvast.vastir.build.Body;
import dev.supirvast.vastir.core.Buffer;
import dev.supirvast.vastir.core.Expr;
import dev.supirvast.vastir.core.Function;
import dev.supirvast.vastir.core.LocalVar;
import dev.supirvast.vastir.tools.Accelerator;
import dev.supirvast.vastir.tools.DispatchSequence;
import dev.supirvast.vastir.tools.GpuContext;
import dev.supirvast.vastir.tools.KernelColumn;
import dev.supirvast.vastir.tools.KernelHandle;
import dev.supirvast.vastir.tools.KernelSpec;
import dev.supirvast.vastir.tools.ResidentBuffer;
import dev.supirvast.vastir.type.Type;
import dev.vexelray.sim.core.coupling.Load;
import dev.vexelray.sim.core.coupling.Solid;
import dev.vexelray.sim.core.gui.Recording;
import dev.vexelray.sim.fluid.gui.ParticleSimulation3;
import dev.vexelray.sim.fluid.particle.Flip3;
import dev.vexelray.sim.rigid.box.Boxes;
import dev.vexelray.sim.rigid.gui.BoxSimulation;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleFunction;

import static dev.supirvast.vastir.build.Body.F32;
import static dev.supirvast.vastir.build.Body.add;
import static dev.supirvast.vastir.build.Body.f;
import static dev.supirvast.vastir.build.Body.i;
import static dev.supirvast.vastir.build.Body.lt;
import static dev.supirvast.vastir.build.Body.mul;
import static dev.supirvast.vastir.build.Body.sub;
import static dev.supirvast.vastir.build.Body.v;

/**
 * The water ({@link ParticleSimulation3}) and one box ({@link BoxSimulation}) coupled as {@link
 * dev.vexelray.sim.physics.Coupling} couples them, an interval at a time, with the exchange kept on the device: the
 * water's load handed to the box, and the box handed back to the water as its solid, by two kernels of this class's own,
 * so an interval is submitted whole and nothing waits for it.
 *
 * <h2>An interval</h2>
 *
 * Each runs the {@code Coupling}'s way round, on the context's one queue, whose barriers order each submission after
 * everything before it:
 *
 * <ol>
 *   <li>the water's steps, the solid held where it was last written ({@link ParticleSimulation3#advance}), a
 *       submission each;</li>
 *   <li>then the rest as one submission, recorded once ({@link Recording}):
 *     <ol>
 *       <li>the impulses the water gave the solid summed ({@link ParticleSimulation3#recordSumLoad});</li>
 *       <li>{@link #handLoad}: those sums in the contract's newtons into the box's {@link Boxes#EXTERNAL}, with the
 *           held push ({@link #push}) beside them;</li>
 *       <li>the box's step ({@link BoxSimulation#recordStep});</li>
 *       <li>{@link #handSolid}: where the box is now into the water's {@code solid}, for the next interval's
 *           steps.</li>
 *     </ol></li>
 * </ol>
 *
 * <p>The host waits only when it asks where the box is ({@link #solid}) or what the water did to it ({@link #load}),
 * and when the box is started again ({@link #restart}) or the push changes. The {@code Coupling} over {@link
 * CoupledWater} and {@link CoupledBoxes} is the same exchange through the host, two waits an interval: the reference
 * this is held to ({@code ChainedCouplingTest}).
 *
 * <p>The water and the box must be on {@code context}, a GPU's, which they and this share. One thread's.
 */
public final class ChainedCoupling implements AutoCloseable {

    /** {@link #couple}'s words. */
    static final int FORCE_SCALE = 0;
    static final int TORQUE_SCALE = 1;
    /** The held push: a force, in newtons, then an angular acceleration, in radians a second squared. */
    static final int PUSH_FORCE = 2;
    static final int PUSH_SPIN = 5;
    /** The box's moments of inertia about its own axes, and their inverses. */
    static final int INERTIA = 8;
    static final int INVERSE_INERTIA = 11;
    /** One over the node spacing, and the box's half-extents in nodes. */
    static final int INVERSE_CELL = 14;
    static final int HALF = 15;
    static final int COUPLE_WORDS = 18;

    private static final int WORKGROUP = 32;
    private static final String[] TURN = {"qx", "qy", "qz", "qw"};
    static final String[] LOAD_NAMES = {"load", "couple", "qx", "qy", "qz", "qw", Boxes.EXTERNAL};
    static final String[] SOLID_NAMES = {"x", "y", "z", "u", "v", "w", "lx", "ly", "lz", "qx", "qy", "qz", "qw",
            "couple", "solid"};

    private final ParticleSimulation3 water;
    private final BoxSimulation box;
    private final double cell;
    private final double density;
    private final double rho0;
    private final int steps;
    private final double interval;
    private final Accelerator accelerator;
    private final ResidentBuffer couple;
    /** The sum, {@link #handLoad}, the box's step and {@link #handSolid}: the exchange, one submission. */
    private final DispatchSequence exchange;
    private final float[] words = new float[COUPLE_WORDS];
    private long intervals;
    /** Whether intervals have been submitted since the host last waited for them. */
    private boolean inFlight;
    private Solid solid;
    private Load load = Load.NONE;

    /**
     * @param water    the water, made with a solid ({@code ParticleSimulation3.prepareWithSolid}) on {@code context},
     *                 and loaded
     * @param step     the length of its step, in seconds, as its parameters have it
     * @param cell     its node spacing, in metres
     * @param density  its density at rest, in kilograms a cubic metre
     * @param rho0     its rest density in its own units, as its parameters have it
     * @param box      one box, on {@code context}, started
     * @param params   the box's parameters for a step of so many seconds ({@code Boxes.params}): set once, for the
     *                 interval
     * @param exchange how often the two exchange, in seconds: rounded to a whole number of the water's steps
     */
    public ChainedCoupling(GpuContext context, ParticleSimulation3 water, double step, double cell, double density,
                           double rho0, BoxSimulation box, DoubleFunction<int[]> params, double exchange) {
        if (!(exchange > 0)) {
            throw new IllegalArgumentException("an exchange takes some time, got " + exchange);
        }
        if (box.bodies() != 1) {
            throw new IllegalArgumentException("one box, got " + box.bodies());
        }
        this.water = water;
        this.box = box;
        this.cell = cell;
        this.density = density;
        this.rho0 = rho0;
        this.steps = Math.max(1, (int) Math.round(exchange / step));
        this.interval = steps * step;
        this.accelerator = Accelerator.on(context);
        this.couple = accelerator.allocate(F32, COUPLE_WORDS);
        List<ResidentBuffer> loads = new ArrayList<>();
        loads.add(water.resident("load"));
        loads.add(couple);
        for (String q : TURN) {
            loads.add(box.resident(q));
        }
        loads.add(box.resident(Boxes.EXTERNAL));
        List<ResidentBuffer> solids = new ArrayList<>();
        for (String field : Boxes.STATE) {
            solids.add(box.resident(field));
        }
        solids.add(couple);
        solids.add(water.resident("solid"));
        DispatchSequence.Builder sequence = accelerator.sequence();
        water.recordSumLoad(accelerator, sequence);
        sequence.dispatch(register(handLoad(), loads), loads, 1);
        box.recordStep(accelerator, sequence);
        sequence.dispatch(register(handSolid(), solids), solids, 1);
        this.exchange = sequence.build();
        box.params(params.apply(interval));
        restart();
    }

    private KernelHandle register(Function kernel, List<ResidentBuffer> buffers) {
        List<KernelColumn> columns = new ArrayList<>();
        for (int k = 0; k < buffers.size(); k++) {
            columns.add(KernelColumn.output("b" + k, k, F32).withLength(buffers.get(k).elements()));
        }
        return accelerator.register(new KernelSpec(kernel, columns).withWorkgroupSize(WORKGROUP)).orElseThrow();
    }

    /** The interval the two run between exchanges, in seconds: a whole number of the water's steps. */
    public double interval() {
        return interval;
    }

    /** The water's steps in an interval. */
    public int steps() {
        return steps;
    }

    /** The coupled time run, in seconds. */
    public double time() {
        return intervals * interval;
    }

    /** Submits {@code count} intervals, and waits for none of them. */
    public void advance(int count) {
        for (int k = 0; k < count; k++) {
            water.advance(steps);
            exchange.run();
            box.stepped();
            intervals++;
        }
        inFlight |= count > 0;
    }

    /** Submits as many intervals as fill {@code seconds}, rounded to the nearest. */
    public void run(double seconds) {
        advance((int) Math.max(0, Math.round(seconds / interval)));
    }

    /**
     * The box as it is after the last interval, which is where the water sees it in the next; as it was started, before
     * the first. Waits for the intervals submitted.
     */
    public Solid solid() {
        settle();
        return solid;
    }

    /** What the water did to the box over the last interval; none before the first. Waits for the intervals submitted. */
    public Load load() {
        settle();
        return load;
    }

    private void settle() {
        if (inFlight) {
            accelerator.finish();
            solid = box.solid(0);
            load = water.summedLoad(cell, density, rho0, interval);
            inFlight = false;
        }
    }

    /** As {@link #restart}, and the coupled time from zero again, with nothing owed: for a world begun again. */
    public void reset() {
        restart();
        intervals = 0;
        load = Load.NONE;
    }

    /**
     * The box was started again ({@link BoxSimulation#start}), somewhere else or moving otherwise: the water is told
     * where it is now, and the box's mass and shape are read again. Waits for what was submitted.
     */
    public void restart() {
        accelerator.finish();
        inFlight = false;
        Solid now = box.solid(0);
        solid = now;
        water.solid(now, cell);
        double[] moment = box.moment(0);
        words[FORCE_SCALE] = (float) (density * cell * cell * cell / rho0 * cell / interval);
        words[TORQUE_SCALE] = (float) (words[FORCE_SCALE] * cell);
        for (int a = 0; a < 3; a++) {
            words[INERTIA + a] = (float) moment[a];
            words[INVERSE_INERTIA + a] = (float) (1 / moment[a]);
        }
        words[INVERSE_CELL] = (float) (1 / cell);
        words[HALF] = (float) (now.hx() / cell);
        words[HALF + 1] = (float) (now.hy() / cell);
        words[HALF + 2] = (float) (now.hz() / cell);
        couple.write(bits(words));
    }

    /**
     * A push held on the box from the next interval on, beside the water's load, until it is told again: an
     * acceleration, so the force is the box's mass times it, and an angular one, so the torque is its inertia, turned
     * into the world's frame, times it. A heavy box and a light one move alike. Waits for what was submitted, when it
     * changes.
     */
    public void push(double au, double av, double aw, double aox, double aoy, double aoz) {
        double m = box.mass(0);
        float[] next = words.clone();
        double[] values = {m * au, m * av, m * aw, aox, aoy, aoz};
        for (int k = 0; k < 6; k++) {
            next[PUSH_FORCE + k] = (float) values[k];
        }
        if (!java.util.Arrays.equals(next, words)) {
            System.arraycopy(next, 0, words, 0, COUPLE_WORDS);
            couple.write(bits(words));
        }
    }

    private static int[] bits(float[] values) {
        int[] out = new int[values.length];
        for (int k = 0; k < values.length; k++) {
            out[k] = Float.floatToRawIntBits(values[k]);
        }
        return out;
    }

    @Override
    public void close() {
        exchange.close();
        accelerator.close();
    }

    private static List<Buffer> bind(String... names) {
        List<Buffer> buffers = new ArrayList<>();
        for (int k = 0; k < names.length; k++) {
            buffers.add(new Buffer(names[k], k, F32));
        }
        return buffers;
    }

    private static Function function(String name, Body b) {
        return new Function(name, new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /** {@code R}, row by row, of the unit quaternion in {@code q}: {@code r[i][j]}. */
    private static LocalVar[][] rotation(Body t, LocalVar[] q) {
        Expr x = v(q[0]);
        Expr y = v(q[1]);
        Expr z = v(q[2]);
        Expr w = v(q[3]);
        Expr two = f(2);
        Expr[][] r = {
                {sub(f(1), mul(two, add(mul(y, y), mul(z, z)))), mul(two, sub(mul(x, y), mul(z, w))),
                        mul(two, add(mul(x, z), mul(y, w)))},
                {mul(two, add(mul(x, y), mul(z, w))), sub(f(1), mul(two, add(mul(x, x), mul(z, z)))),
                        mul(two, sub(mul(y, z), mul(x, w)))},
                {mul(two, sub(mul(x, z), mul(y, w))), mul(two, add(mul(y, z), mul(x, w))),
                        sub(f(1), mul(two, add(mul(x, x), mul(y, y))))}};
        LocalVar[][] out = new LocalVar[3][3];
        for (int a = 0; a < 3; a++) {
            for (int b = 0; b < 3; b++) {
                out[a][b] = t.let("r" + a + b, r[a][b]);
            }
        }
        return out;
    }

    /** {@code R · diag(d) · Rᵀ · a}: into the body's frame, scaled along its axes, and back. */
    private static Expr[] turned(Body t, String name, LocalVar[][] r, Expr[] d, Expr[] a) {
        LocalVar[] own = new LocalVar[3];
        for (int k = 0; k < 3; k++) {
            Expr dot = add(add(mul(v(r[0][k]), a[0]), mul(v(r[1][k]), a[1])), mul(v(r[2][k]), a[2]));
            own[k] = t.let(name + k, mul(d[k], dot));
        }
        Expr[] out = new Expr[3];
        for (int k = 0; k < 3; k++) {
            out[k] = add(add(mul(v(r[k][0]), v(own[0])), mul(v(r[k][1]), v(own[1]))), mul(v(r[k][2]), v(own[2])));
        }
        return out;
    }

    /**
     * One invocation: the water's six sums ({@code load}, node units over the interval) to newtons and newton-metres,
     * with the held push added, into the box's {@link Boxes#EXTERNAL}. The push's torque is {@code R I Rᵀ α}, turned by
     * the box as it is when the interval begins.
     */
    static Function handLoad() {
        List<Buffer> bs = bind(LOAD_NAMES);
        Buffer sums = bs.get(0);
        Buffer couple = bs.get(1);
        Buffer external = bs.get(6);
        Body b = new Body();
        LocalVar one = b.let("one", new Expr.InvocationId());
        b.when(lt(v(one), i(1)), t -> {
            LocalVar[] q = new LocalVar[4];
            for (int k = 0; k < 4; k++) {
                q[k] = t.let("q" + k, Body.load(bs.get(2 + k), i(0)));
            }
            LocalVar[][] r = rotation(t, q);
            Expr[] inertia = new Expr[3];
            Expr[] spin = new Expr[3];
            for (int k = 0; k < 3; k++) {
                inertia[k] = Body.load(couple, i(INERTIA + k));
                spin[k] = Body.load(couple, i(PUSH_SPIN + k));
            }
            Expr[] torque = turned(t, "own", r, inertia, spin);
            LocalVar force = t.let("force", Body.load(couple, i(FORCE_SCALE)));
            LocalVar moment = t.let("moment", Body.load(couple, i(TORQUE_SCALE)));
            for (int k = 0; k < 3; k++) {
                t.store(external, i(k), add(mul(Body.load(sums, i(k)), v(force)), Body.load(couple, i(PUSH_FORCE + k))));
                t.store(external, i(3 + k), add(mul(Body.load(sums, i(3 + k)), v(moment)), torque[k]));
            }
        });
        return function("coupleHandLoad", b);
    }

    /**
     * One invocation: the box's state ({@link Boxes#STATE}) into the water's {@code solid}, as {@link Flip3#solid}
     * writes it: lengths and velocities in nodes, and the angular velocity worked out from the angular momentum it
     * keeps, {@code R I⁻¹ Rᵀ L}.
     */
    static Function handSolid() {
        List<Buffer> bs = bind(SOLID_NAMES);
        Buffer couple = bs.get(13);
        Buffer out = bs.get(14);
        Body b = new Body();
        LocalVar one = b.let("one", new Expr.InvocationId());
        b.when(lt(v(one), i(1)), t -> {
            LocalVar inverse = t.let("inverse", Body.load(couple, i(INVERSE_CELL)));
            LocalVar[] q = new LocalVar[4];
            for (int k = 0; k < 4; k++) {
                q[k] = t.let("q" + k, Body.load(bs.get(9 + k), i(0)));
            }
            LocalVar[][] r = rotation(t, q);
            Expr[] inverseInertia = new Expr[3];
            Expr[] momentum = new Expr[3];
            for (int k = 0; k < 3; k++) {
                inverseInertia[k] = Body.load(couple, i(INVERSE_INERTIA + k));
                momentum[k] = Body.load(bs.get(6 + k), i(0));
            }
            Expr[] omega = turned(t, "own", r, inverseInertia, momentum);
            for (int k = 0; k < 3; k++) {
                t.store(out, i(k), mul(Body.load(bs.get(k), i(0)), v(inverse)));
                t.store(out, i(7 + k), Body.load(couple, i(HALF + k)));
                t.store(out, i(10 + k), mul(Body.load(bs.get(3 + k), i(0)), v(inverse)));
                t.store(out, i(13 + k), omega[k]);
            }
            for (int k = 0; k < 4; k++) {
                t.store(out, i(3 + k), v(q[k]));
            }
        });
        return function("coupleHandSolid", b);
    }
}
