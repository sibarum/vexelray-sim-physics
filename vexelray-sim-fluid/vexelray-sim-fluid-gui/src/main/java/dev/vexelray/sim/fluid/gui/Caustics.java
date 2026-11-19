package dev.vexelray.sim.fluid.gui;

import dev.supirvast.vastir.build.Body;
import dev.supirvast.vastir.core.AtomicOp;
import dev.supirvast.vastir.core.Buffer;
import dev.supirvast.vastir.core.Expr;
import dev.supirvast.vastir.core.Function;
import dev.supirvast.vastir.core.LocalVar;
import dev.supirvast.vastir.core.MathFn;
import dev.supirvast.vastir.tools.Accelerator;
import dev.supirvast.vastir.tools.Completion;
import dev.supirvast.vastir.tools.DispatchSequence;
import dev.supirvast.vastir.tools.KernelColumn;
import dev.supirvast.vastir.tools.KernelHandle;
import dev.supirvast.vastir.tools.KernelSpec;
import dev.supirvast.vastir.tools.ResidentBuffer;
import dev.supirvast.vastir.type.Type;
import dev.vexelray.gui.core.Feed;
import dev.vexelray.sim.core.coupling.Solid;
import dev.vexelray.sim.core.gui.FeedKeeper;
import dev.vexelray.sim.fluid.particle.Flip3;

import java.util.ArrayList;
import java.util.List;

import static dev.supirvast.vastir.build.Body.F32;
import static dev.supirvast.vastir.build.Body.I32;
import static dev.supirvast.vastir.build.Body.add;
import static dev.supirvast.vastir.build.Body.and;
import static dev.supirvast.vastir.build.Body.div;
import static dev.supirvast.vastir.build.Body.f;
import static dev.supirvast.vastir.build.Body.floor;
import static dev.supirvast.vastir.build.Body.gt;
import static dev.supirvast.vastir.build.Body.i;
import static dev.supirvast.vastir.build.Body.load;
import static dev.supirvast.vastir.build.Body.lt;
import static dev.supirvast.vastir.build.Body.max;
import static dev.supirvast.vastir.build.Body.min;
import static dev.supirvast.vastir.build.Body.mod;
import static dev.supirvast.vastir.build.Body.mul;
import static dev.supirvast.vastir.build.Body.neg;
import static dev.supirvast.vastir.build.Body.not;
import static dev.supirvast.vastir.build.Body.sqrt;
import static dev.supirvast.vastir.build.Body.sub;
import static dev.supirvast.vastir.build.Body.toFloat;
import static dev.supirvast.vastir.build.Body.toInt;
import static dev.supirvast.vastir.build.Body.v;

/**
 * The light the water's surface gathers onto the pool's floor, traced forward from the sun through the same step's
 * surface, on the device the simulation computes on, and kept beside that step's grid in one buffer, so a picture of
 * the two can never show a surface and the light under it from different steps.
 *
 * <h2>How</h2>
 *
 * <ol>
 *   <li><b>The surface's height</b>, column by column: the topmost node where the mass crosses half of rest, between
 *       nodes by the two masses. A column with no water has its height at the floor. The same pass copies the grid
 *       into the buffer the picture is kept from.</li>
 *   <li><b>Smoothed</b>, by a 3 × 3 binomial over the columns. The grid's particles leave a grain in the height of a
 *       few hundredths of a node, which a surface traced exactly would turn into a speckle of light that changes every
 *       step; the waves are wider than the blur.</li>
 *   <li><b>Photons.</b> A {@code photons × photons} lattice over the floor's span, each entering the water at the
 *       height there, read bicubically (Catmull–Rom), so the normal is continuous across columns and the light shows
 *       no grid. Each is bent once per colour, by water's index for red, green and blue, and goes on to the floor,
 *       where it adds its share to the four texels around it with integer atomics. It carries what Fresnel lets in,
 *       the light the tilted facet catches over its share of the floor, and what the water absorbs on the way down.
 *       A photon whose way from the sun or to the floor crosses the solid is not counted: the solid's shadow.</li>
 *   <li><b>Resolved</b>: the counts into light, where 1 is a floor in the open under the same sun, written after the
 *       grid.</li>
 * </ol>
 *
 * <p>The light is sharp where the waves focus it, not where the grid is fine: a smooth surface over a floor past its
 * waves' focal length draws the bright lines of a pool by itself. Colour splits only where light is focused, so the
 * dispersion shows as fringes on the sharpest lines; at water's own dispersion and a tank this size they are a fraction
 * of a millimetre, so {@link #run} takes a factor to widen it.
 *
 * <h2>Where</h2>
 *
 * In nodes: node {@code (i, j, k)} at {@code (i, j, k)}. The floor is the plane {@code j = WALL}, inside the walls,
 * from {@code WALL} to {@code n − 1 − WALL} along {@code x} and {@code z}, which the map covers in
 * {@code map × map} texels, texel {@code (col, row)} along {@code x} and {@code z}, a channel at a time. The buffer kept
 * is the grid's {@code nx·ny·nz} words, then red's map, green's and blue's.
 *
 * <p>The stepping thread's, as the simulation is: made, run and closed on it, before the simulation closes.
 */
public final class Caustics implements AutoCloseable {

    /** Texels along a side of the floor's map. */
    public static final int MAP = 256;

    /** Photons along a side of the lattice: about nine to a texel of a flat floor. */
    public static final int PHOTONS = 768;

    /** Where the pool's lining is, in nodes in from the grid's faces: where the fluid's walls hold it. */
    static final double LINING = Flip3.WALL;

    /** Water's index for red, green and blue light (656, 546 and 436 nm, about), and the middle one. */
    static final double[] IOR = {1.3311, 1.3345, 1.3404};
    private static final double MIDDLE = IOR[1];

    /** Reflectance straight on, for what gets in. */
    private static final double F0 = 0.02;

    /** A photon's light in quanta: at about nine to a flat texel and a focus of a few hundred, far from 2^31. */
    private static final double SCALE = 2048;

    private static final int WORKGROUP = 64;
    private static final int PARAM_WORDS = 4 + Flip3.SOLID_WORDS + 1;

    private final Accelerator accelerator;
    private final int nx;
    private final int ny;
    private final int nz;
    private final int map;
    private final int photons;
    private final double cell;
    private final ResidentBuffer params;
    private final ResidentBuffer heights;
    private final ResidentBuffer smooth;
    private final ResidentBuffer counts;
    private final ResidentBuffer shown;
    private final List<KernelHandle> kernels = new ArrayList<>();
    private final DispatchSequence sequence;
    private Completion last;

    /**
     * @param accelerator the simulation's, where {@code mass} is
     * @param mass        the grid's node masses, {@code nx·ny·nz} floats, index {@code (k·ny + j)·nx + i}
     * @param restMass    the mass of a node of rest fluid
     */
    Caustics(Accelerator accelerator, ResidentBuffer mass, int nx, int ny, int nz, double restMass, int map,
             int photons) {
        this.accelerator = accelerator;
        this.nx = nx;
        this.ny = ny;
        this.nz = nz;
        this.map = map;
        this.photons = photons;
        this.cell = FluidField.cell(nx, ny, nz);
        int columns = nx * nz;
        int texels = 3 * map * map;
        params = accelerator.allocateReadout(F32, PARAM_WORDS);
        heights = accelerator.allocate(F32, columns);
        smooth = accelerator.allocate(F32, columns);
        counts = accelerator.allocate(I32, texels);
        shown = accelerator.allocate(F32, words(nx, ny, nz, map));

        KernelHandle surface = register(heightsKernel(restMass), List.of(
                column("gm", 0, F32, nx * ny * nz), column("height", 1, F32, columns),
                column("shown", 2, F32, words(nx, ny, nz, map))));
        KernelHandle blur = register(smoothKernel(), List.of(
                column("height", 0, F32, columns), column("smooth", 1, F32, columns)));
        KernelHandle clear = register(clearKernel(), List.of(column("count", 0, I32, texels)));
        KernelHandle trace = register(photonKernel(), List.of(
                column("smooth", 0, F32, columns), column("params", 1, F32, PARAM_WORDS),
                column("count", 2, I32, texels)));
        KernelHandle resolve = register(resolveKernel(), List.of(
                column("count", 0, I32, texels), column("shown", 1, F32, words(nx, ny, nz, map))));
        sequence = accelerator.sequence()
                .dispatch(surface, List.of(mass, heights, shown), columns)
                .dispatch(blur, List.of(heights, smooth), columns)
                .dispatch(clear, List.of(counts), texels)
                .dispatch(trace, List.of(smooth, params, counts), photons * photons)
                .dispatch(resolve, List.of(counts, shown), texels)
                .build();
    }

    /** The words a step takes kept with its light: the grid, then three maps of {@code map × map}. */
    public static int words(int nx, int ny, int nz, int map) {
        return nx * ny * nz + 3 * map * map;
    }

    /** The words this keeps a step in. */
    public int words() {
        return words(nx, ny, nz, map);
    }

    /** Texels along a side of the floor's map. */
    public int map() {
        return map;
    }

    /**
     * The light the surface as it stands gathers, worked out beside it: one submission, ordered after the steps
     * submitted before it, and no wait but for the last run, which still reads what is written here.
     *
     * @param sunX       toward the light, unit length, in the grid's frame ({@code y} up); likewise {@code sunY},
     *                   {@code sunZ}
     * @param dispersion how many times water's own dispersion to bend the colours apart by: 1 is water's
     * @param solid      what casts a shadow, or null
     * @param metres     a node's spacing in metres, the contract's unit the solid is in
     */
    public void run(double sunX, double sunY, double sunZ, double dispersion, Solid solid, double metres) {
        if (last != null) {
            last.await();
        }
        int[] words = new int[PARAM_WORDS];
        words[0] = Float.floatToRawIntBits((float) sunX);
        words[1] = Float.floatToRawIntBits((float) sunY);
        words[2] = Float.floatToRawIntBits((float) sunZ);
        words[3] = Float.floatToRawIntBits((float) dispersion);
        if (solid != null) {
            System.arraycopy(Flip3.solid(solid, metres), 0, words, 4, Flip3.SOLID_WORDS);
            words[PARAM_WORDS - 1] = Float.floatToRawIntBits(1f);
        }
        params.poke(words);
        last = sequence.run();
    }

    /** The floor's light as the last run left it, red's map then green's and blue's: a readback, for tests. */
    float[] light() {
        if (last != null) {
            last.await();
        }
        int[] words = shown.read();
        int offset = nx * ny * nz;
        float[] out = new float[words.length - offset];
        for (int k = 0; k < out.length; k++) {
            out[k] = Float.intBitsToFloat(words[offset + k]);
        }
        return out;
    }

    /** A keeper of what {@link #run} leaves, grid and light, in {@code feed}: a step of {@link #words} words. */
    public FeedKeeper keeper(Feed feed) {
        return FeedKeeper.beside(accelerator, shown, feed);
    }

    /** Waits for the last run, and frees what is this pass's own; the accelerator is the simulation's. */
    @Override
    public void close() {
        if (last != null) {
            last.await();
        }
        sequence.close();
        for (KernelHandle kernel : kernels) {
            accelerator.release(kernel);
        }
        for (ResidentBuffer buffer : List.of(params, heights, smooth, counts, shown)) {
            buffer.close();
        }
    }

    private KernelHandle register(Function kernel, List<KernelColumn> columns) {
        KernelHandle handle = accelerator.register(new KernelSpec(kernel, columns).withWorkgroupSize(WORKGROUP))
                .orElseThrow();
        kernels.add(handle);
        return handle;
    }

    private static KernelColumn column(String name, int binding, Type type, int length) {
        return KernelColumn.output(name, binding, type).withLength(length);
    }

    // --- the kernels -------------------------------------------------------------------------------------------

    /**
     * One invocation a column: the grid's column copied to where it is kept, and the height of the topmost crossing of
     * half of rest, or the floor's for a dry column.
     */
    private Function heightsKernel(double restMass) {
        Buffer gm = new Buffer("gm", 0, F32);
        Buffer height = new Buffer("height", 1, F32);
        Buffer kept = new Buffer("shown", 2, F32);
        double iso = 0.5 * restMass;
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(lt(v(c), i(nx * nz)), t -> {
            LocalVar col = t.let("col", mod(v(c), i(nx)));
            LocalVar row = t.let("row", div(v(c), i(nx)));
            LocalVar top = t.let("top", f(LINING));
            LocalVar j = t.let("j", i(1));
            LocalVar at = t.let("at", add(mul(mul(v(row), i(ny)), i(nx)), v(col)));
            LocalVar below = t.let("below", load(gm, v(at)));
            LocalVar here = t.let("here", f(0));
            t.store(kept, v(at), v(below));
            t.loop(lt(v(j), i(ny)), l -> {
                l.set(at, add(mul(add(mul(v(row), i(ny)), v(j)), i(nx)), v(col)));
                l.set(here, load(gm, v(at)));
                l.store(kept, v(at), v(here));
                l.when(and(not(lt(v(below), f(iso))), lt(v(here), f(iso))), w -> w.set(top,
                        add(sub(toFloat(v(j)), f(1)), div(sub(v(below), f(iso)), sub(v(below), v(here))))));
                l.set(below, v(here));
                l.set(j, add(v(j), i(1)));
            });
            t.store(height, v(c), max(v(top), f(LINING)));
        });
        return new Function("causticsHeights", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /** One invocation a column: a 3 × 3 binomial of the heights, the columns held inside the walls. */
    private Function smoothKernel() {
        Buffer height = new Buffer("height", 0, F32);
        Buffer out = new Buffer("smooth", 1, F32);
        int[] binomial = {1, 2, 1};
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(lt(v(c), i(nx * nz)), t -> {
            LocalVar col = t.let("col", toFloat(mod(v(c), i(nx))));
            LocalVar row = t.let("row", toFloat(div(v(c), i(nx))));
            Expr sum = f(0);
            for (int a = -1; a <= 1; a++) {
                for (int d = -1; d <= 1; d++) {
                    Expr x = inside(add(v(col), f(a)), nx);
                    Expr z = inside(add(v(row), f(d)), nz);
                    Expr h = load(height, toInt(add(mul(z, f(nx)), x)));
                    sum = add(sum, mul(f(binomial[a + 1] * binomial[d + 1] / 16.0), h));
                }
            }
            t.store(out, v(c), sum);
        });
        return new Function("causticsSmooth", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    private static Function clearKernel() {
        Buffer count = new Buffer("count", 0, I32);
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(lt(v(c), new Expr.InvocationCount()), t -> t.store(count, v(c), i(0)));
        return new Function("causticsClear", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /** One invocation a photon: into the water, bent per colour, to the floor, unless the solid is in the way. */
    private Function photonKernel() {
        Buffer height = new Buffer("smooth", 0, F32);
        Buffer param = new Buffer("params", 1, F32);
        Buffer count = new Buffer("count", 2, I32);
        double spanX = nx - 1 - 2 * LINING;
        double spanZ = nz - 1 - 2 * LINING;
        Body b = new Body();
        LocalVar p = b.let("p", new Expr.InvocationId());
        b.when(lt(v(p), i(photons * photons)), t -> {
            LocalVar x = t.let("x", add(f(LINING), mul(add(toFloat(mod(v(p), i(photons))), f(0.5)),
                    f(spanX / photons))));
            LocalVar z = t.let("z", add(f(LINING), mul(add(toFloat(div(v(p), i(photons))), f(0.5)),
                    f(spanZ / photons))));

            // The height and its slope, bicubic (Catmull–Rom) over the 4 × 4 columns around.
            LocalVar fx = t.let("fx", floor(v(x)));
            LocalVar fz = t.let("fz", floor(v(z)));
            LocalVar tx = t.let("tx", sub(v(x), v(fx)));
            LocalVar tz = t.let("tz", sub(v(z), v(fz)));
            Expr[] wx = catmullRom(t, "wx", v(tx));
            Expr[] wz = catmullRom(t, "wz", v(tz));
            Expr[] dx = catmullRomSlope(t, "dx", v(tx));
            Expr[] dz = catmullRomSlope(t, "dz", v(tz));
            Expr h = f(0);
            Expr hx = f(0);
            Expr hz = f(0);
            for (int a = 0; a < 4; a++) {
                for (int d = 0; d < 4; d++) {
                    Expr col = inside(add(v(fx), f(a - 1)), nx);
                    Expr row = inside(add(v(fz), f(d - 1)), nz);
                    LocalVar at = t.let("h" + a + d, load(height, toInt(add(mul(row, f(nx)), col))));
                    h = add(h, mul(mul(wx[a], wz[d]), v(at)));
                    hx = add(hx, mul(mul(dx[a], wz[d]), v(at)));
                    hz = add(hz, mul(mul(wx[a], dz[d]), v(at)));
                }
            }
            LocalVar y = t.let("y", h);
            LocalVar gx = t.let("gx", hx);
            LocalVar gz = t.let("gz", hz);

            // The normal, toward the sun, and what gets in.
            LocalVar len = t.let("len", sqrt(add(add(mul(v(gx), v(gx)), mul(v(gz), v(gz))), f(1))));
            LocalVar nx_ = t.let("nX", div(neg(v(gx)), v(len)));
            LocalVar ny_ = t.let("nY", div(f(1), v(len)));
            LocalVar nz_ = t.let("nZ", div(neg(v(gz)), v(len)));
            LocalVar sx = t.let("sX", load(param, i(0)));
            LocalVar sy = t.let("sY", load(param, i(1)));
            LocalVar sz = t.let("sZ", load(param, i(2)));
            LocalVar spread = t.let("spread", load(param, i(3)));
            LocalVar cosi = t.let("cosi", max(add(add(mul(v(nx_), v(sx)), mul(v(ny_), v(sy))), mul(v(nz_), v(sz))),
                    f(0)));
            LocalVar off = t.let("off", sub(f(1), v(cosi)));
            LocalVar off2 = t.let("off2", mul(v(off), v(off)));
            LocalVar fresnel = t.let("fresnel", add(f(F0), mul(f(1 - F0), mul(mul(v(off2), v(off2)), v(off)))));
            // The facet's light over the floor it stands for, against a flat floor's: cos·len over the sun's height.
            LocalVar carried = t.let("carried", div(mul(mul(sub(f(1), v(fresnel)), v(cosi)), v(len)),
                    max(v(sy), f(0.05))));

            // The solid, in its own frame: the way from the sun to here.
            LocalVar solid = t.let("hasSolid", load(param, i(PARAM_WORDS - 1)));
            Box box = Box.load(t, param, 4);
            LocalVar lit = t.let("lit", v(carried));
            t.when(and(gt(v(solid), f(0.5)), box.hits(t, "sun", v(x), v(y), v(z), v(sx), v(sy), v(sz), f(1e6))),
                    s -> s.set(lit, f(0)));

            for (int channel = 0; channel < 3; channel++) {
                final int ch = channel;
                String k = "c" + ch;
                double absorb = WaterShading.CLEAR_ABSORB[ch] * cell;
                // This colour's index, the middle one's and the spread from it widened.
                LocalVar eta = t.let(k + "eta", div(f(1), add(f(MIDDLE), mul(v(spread), f(IOR[ch] - MIDDLE)))));
                LocalVar root = t.let(k + "root", sqrt(max(sub(f(1), mul(mul(v(eta), v(eta)),
                        sub(f(1), mul(v(cosi), v(cosi))))), f(0))));
                LocalVar along = t.let(k + "along", sub(mul(v(eta), v(cosi)), v(root)));
                // Bent: η·(−sun) + (η·cos − root)·n.
                LocalVar ux = t.let(k + "ux", add(mul(v(eta), neg(v(sx))), mul(v(along), v(nx_))));
                LocalVar uy = t.let(k + "uy", add(mul(v(eta), neg(v(sy))), mul(v(along), v(ny_))));
                LocalVar uz = t.let(k + "uz", add(mul(v(eta), neg(v(sz))), mul(v(along), v(nz_))));
                LocalVar down = t.let(k + "down", div(sub(v(y), f(LINING)), max(neg(v(uy)), f(1e-3))));
                LocalVar mx = t.let(k + "mx", sub(mul(add(v(x), mul(v(ux), v(down))),
                        f(map / spanX)), f(map * LINING / spanX + 0.5)));
                LocalVar mz = t.let(k + "mz", sub(mul(add(v(z), mul(v(uz), v(down))), f(map / spanZ)),
                        f(map * LINING / spanZ + 0.5)));
                LocalVar light = t.let(k + "light", mul(v(lit), new Expr.MathCall(MathFn.EXP, F32,
                        List.of(mul(f(-absorb), v(down))))));
                if (ch == 1) {
                    // The way down, once, by green's: the colours part by less than the solid's edge could show.
                    t.when(and(gt(v(solid), f(0.5)), box.hits(t, "down", v(x), v(y), v(z), v(ux), v(uy), v(uz),
                            v(down))), s -> s.set(light, f(0)));
                }
                Expr inMap = and(and(not(lt(v(mx), f(0))), lt(v(mx), f(map - 1))),
                        and(and(not(lt(v(mz), f(0))), lt(v(mz), f(map - 1))), gt(v(light), f(0))));
                t.when(inMap, s -> {
                    LocalVar cx = s.let(k + "cx", floor(v(mx)));
                    LocalVar cz = s.let(k + "cz", floor(v(mz)));
                    LocalVar ax = s.let(k + "ax", sub(v(mx), v(cx)));
                    LocalVar az = s.let(k + "az", sub(v(mz), v(cz)));
                    LocalVar base = s.let(k + "base", add(toInt(add(mul(v(cz), f(map)), v(cx))), i(ch * map * map)));
                    LocalVar q = s.let(k + "q", mul(v(light), f(SCALE)));
                    Expr[][] share = {
                            {mul(sub(f(1), v(ax)), sub(f(1), v(az))), mul(v(ax), sub(f(1), v(az)))},
                            {mul(sub(f(1), v(ax)), v(az)), mul(v(ax), v(az))}};
                    for (int r = 0; r < 2; r++) {
                        for (int cc = 0; cc < 2; cc++) {
                            s.atomic(AtomicOp.ADD, count, add(v(base), i(r * map + cc)),
                                    toInt(add(mul(v(q), share[r][cc]), f(0.5))));
                        }
                    }
                });
            }
        });
        return new Function("causticsPhotons", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /** One invocation a texel: its count over a flat floor's under the open sun, after the grid. */
    private Function resolveKernel() {
        Buffer count = new Buffer("count", 0, I32);
        Buffer kept = new Buffer("shown", 1, F32);
        double flat = SCALE * (double) photons * photons / ((double) map * map);
        int offset = nx * ny * nz;
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(lt(v(c), i(3 * map * map)), t ->
                t.store(kept, add(v(c), i(offset)), mul(toFloat(load(count, v(c))), f(1 / flat))));
        return new Function("causticsResolve", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /** A column's coordinate held inside the walls, where the water is. */
    private static Expr inside(Expr at, int n) {
        return Body.clamp(at, f(LINING), f(n - 1 - LINING));
    }

    /** Catmull–Rom's weights for the four nodes around, at {@code t} past the second. */
    private static Expr[] catmullRom(Body b, String name, Expr t) {
        LocalVar s = b.let(name + "t", t);
        LocalVar s2 = b.let(name + "t2", mul(v(s), v(s)));
        LocalVar s3 = b.let(name + "t3", mul(v(s2), v(s)));
        return new Expr[] {
                v(b.let(name + 0, mul(f(0.5), add(add(neg(v(s3)), mul(f(2), v(s2))), neg(v(s)))))),
                v(b.let(name + 1, mul(f(0.5), add(sub(mul(f(3), v(s3)), mul(f(5), v(s2))), f(2))))),
                v(b.let(name + 2, mul(f(0.5), add(add(mul(f(-3), v(s3)), mul(f(4), v(s2))), v(s))))),
                v(b.let(name + 3, mul(f(0.5), sub(v(s3), v(s2)))))};
    }

    /** Their derivatives in {@code t}: the slope, a node at a time. */
    private static Expr[] catmullRomSlope(Body b, String name, Expr t) {
        LocalVar s = b.let(name + "t", t);
        LocalVar s2 = b.let(name + "t2", mul(v(s), v(s)));
        return new Expr[] {
                v(b.let(name + 0, mul(f(0.5), add(add(mul(f(-3), v(s2)), mul(f(4), v(s))), f(-1))))),
                v(b.let(name + 1, mul(f(0.5), sub(mul(f(9), v(s2)), mul(f(10), v(s)))))),
                v(b.let(name + 2, mul(f(0.5), add(add(mul(f(-9), v(s2)), mul(f(8), v(s))), f(1))))),
                v(b.let(name + 3, mul(f(0.5), sub(mul(f(3), v(s2)), mul(f(2), v(s))))))};
    }

    /**
     * The solid as {@link Flip3#solid} encodes it, in nodes: its centre, the quaternion from its frame to the
     * world's, and its half extents.
     */
    private record Box(Expr cx, Expr cy, Expr cz, Expr qx, Expr qy, Expr qz, Expr qw, Expr hx, Expr hy, Expr hz) {

        static Box load(Body b, Buffer param, int from) {
            Expr[] e = new Expr[10];
            String[] names = {"bcx", "bcy", "bcz", "bqx", "bqy", "bqz", "bqw", "bhx", "bhy", "bhz"};
            for (int k = 0; k < 10; k++) {
                e[k] = v(b.let(names[k], Body.load(param, i(from + k))));
            }
            return new Box(e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7], e[8], e[9]);
        }

        /** Whether the ray from {@code o} along {@code d} meets the box within {@code reach}: the slabs, in its frame. */
        Expr hits(Body b, String name, Expr ox, Expr oy, Expr oz, Expr dx, Expr dy, Expr dz, Expr reach) {
            Expr[] r = rotate(b, name + "r", sub(ox, cx), sub(oy, cy), sub(oz, cz));
            Expr[] d = rotate(b, name + "d", dx, dy, dz);
            Expr[] half = {hx, hy, hz};
            Expr near = f(-1e9);
            Expr far = f(1e9);
            for (int a = 0; a < 3; a++) {
                LocalVar inv = b.let(name + "inv" + a, div(f(1), add(d[a], f(1e-7))));
                LocalVar t1 = b.let(name + "t1" + a, mul(sub(neg(half[a]), r[a]), v(inv)));
                LocalVar t2 = b.let(name + "t2" + a, mul(sub(half[a], r[a]), v(inv)));
                near = max(near, min(v(t1), v(t2)));
                far = min(far, max(v(t1), v(t2)));
            }
            LocalVar tNear = b.let(name + "near", near);
            LocalVar tFar = b.let(name + "far", far);
            return and(not(lt(v(tFar), max(v(tNear), f(0)))), lt(v(tNear), reach));
        }

        /** {@code v} into the box's frame: turned by the conjugate of its quaternion. */
        private Expr[] rotate(Body b, String name, Expr x, Expr y, Expr z) {
            // u = −q.xyz; v' = v + 2w(u × v) + 2u × (u × v)
            Expr ux = neg(qx);
            Expr uy = neg(qy);
            Expr uz = neg(qz);
            LocalVar vx = b.let(name + "x", x);
            LocalVar vy = b.let(name + "y", y);
            LocalVar vz = b.let(name + "z", z);
            LocalVar cx1 = b.let(name + "cx", sub(mul(uy, v(vz)), mul(uz, v(vy))));
            LocalVar cy1 = b.let(name + "cy", sub(mul(uz, v(vx)), mul(ux, v(vz))));
            LocalVar cz1 = b.let(name + "cz", sub(mul(ux, v(vy)), mul(uy, v(vx))));
            Expr ccx = sub(mul(uy, v(cz1)), mul(uz, v(cy1)));
            Expr ccy = sub(mul(uz, v(cx1)), mul(ux, v(cz1)));
            Expr ccz = sub(mul(ux, v(cy1)), mul(uy, v(cx1)));
            return new Expr[] {
                    v(b.let(name + "X", add(add(v(vx), mul(mul(f(2), qw), v(cx1))), mul(f(2), ccx)))),
                    v(b.let(name + "Y", add(add(v(vy), mul(mul(f(2), qw), v(cy1))), mul(f(2), ccy)))),
                    v(b.let(name + "Z", add(add(v(vz), mul(mul(f(2), qw), v(cz1))), mul(f(2), ccz))))};
        }
    }

}
