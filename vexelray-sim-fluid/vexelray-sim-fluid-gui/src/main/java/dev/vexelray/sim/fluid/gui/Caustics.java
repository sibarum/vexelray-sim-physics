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
import static dev.supirvast.vastir.build.Body.or;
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
 *       into the buffer the picture is kept from. A column whose crossing is inside the solid (the solid's underside,
 *       where a body floats) is marked, and passes of a fill carry the water's level in from around it, so the water's
 *       level runs in under the solid's edge instead of being pulled down to its underside.</li>
 *   <li><b>Smoothed</b>, by a 3 × 3 binomial over the columns. The grid's particles leave a grain in the height of a
 *       few hundredths of a node, which a surface traced exactly would turn into a speckle of light that changes every
 *       step; the waves are wider than the blur.</li>
 *   <li><b>Photons.</b> A {@code photons × photons} lattice over the floor's span, each entering the water at the
 *       height there, read bicubically (Catmull–Rom), so the normal is continuous across columns and the light shows
 *       no grid. Each is bent once per colour, by water's index for red, green and blue, and goes on to the floor,
 *       where it adds its share to the four texels around it with integer atomics. It carries what Fresnel lets in,
 *       the light the tilted facet catches over its share of the floor, and what the water absorbs on the way down.
 *       A photon whose way from the sun crosses the solid is not counted: the solid's shadow. One that meets the solid
 *       on its way down lands on the face it meets instead of the floor, in that face's map, each colour where its own
 *       bend takes it.</li>
 *   <li><b>Resolved</b>: the counts into light, where 1 is a floor in the open under the same sun, written after the
 *       grid; the faces' counts likewise, where 1 is the open sun on a face square to it, after the run's parameters,
 *       which are kept too so a picture knows where the solid was and the sun for the light it reads.</li>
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
    /** The run's parameters: the sun, the dispersion, the solid as {@link Flip3#solid} has it, and whether there is one. */
    static final int PARAM_WORDS = 4 + Flip3.SOLID_WORDS + 1;
    /** The words the parameters are kept in, beside the light: a whole number of four. */
    static final int PARAM_SLOT = (PARAM_WORDS + 3) / 4 * 4;

    /** Texels along a side of each of the solid's six faces' maps. */
    static final int FACE = 32;

    /** Texels along each side of each of the pool's four walls' maps: along the wall, and from the floor up. */
    static final int WALL_MAP = 64;

    /** A column's height where the solid covers it, which the smoothing fills from the water around. */
    private static final double COVERED = -1;
    /** How far past the solid's faces, in nodes, a column's crossing still counts as the solid's: half a node. */
    private static final double COVERED_MARGIN = 0.5;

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
    private final ResidentBuffer faceCounts;
    private final ResidentBuffer wallCounts;
    private final ResidentBuffer blurred;
    private final ResidentBuffer shown;
    private final List<KernelHandle> kernels = new ArrayList<>();
    /** The fluid the bubbles come from, or null for none; and their buffers, all null with it. */
    private final Bubbles.Source bubbles;
    private final ResidentBuffer counter;
    private final ResidentBuffer state;
    private final ResidentBuffer traits;
    private final ResidentBuffer bubbleParams;
    private final ResidentBuffer heads;
    private final ResidentBuffer next;
    private final ResidentBuffer contacts;
    private final ResidentBuffer choice;
    /** The fluid the thrown water is gathered from, or null for none; and the count of it gathered, null with it. */
    private final Spray.Source spray;
    private final ResidentBuffer sprayCounter;
    /** A node's spacing in metres, as the last run gave it, which the spray's drops are counted by. */
    private final ResidentBuffer sprayParams;
    private final DispatchSequence emptied;
    private final DispatchSequence sequence;
    private Completion last;
    /** How many times the bubbles have been run: each run's dice differ. */
    private int runs;
    /** What of the bubbles' physics is on, as {@link Bubbles#BURST} and {@link Bubbles#MERGE}: both, unless a test holds one. */
    private int physics = Bubbles.BURST | Bubbles.MERGE;
    /** The air let out of the floor ({@link #air}): where and how wide, in metres, how many a second, and what is owed. */
    private double airX;
    private double airZ;
    private double airSpread;
    private double airRate;
    private double owed;

    /**
     * @param accelerator the simulation's, where {@code mass} is
     * @param mass        the grid's node masses, {@code nx·ny·nz} floats, index {@code (k·ny + j)·nx + i}
     * @param restMass    the mass of a node of rest fluid
     */
    Caustics(Accelerator accelerator, ResidentBuffer mass, int nx, int ny, int nz, double restMass, int map,
             int photons) {
        this(accelerator, mass, nx, ny, nz, restMass, map, photons, null);
    }

    /** As above, and the bubbles ({@link Bubbles}) made from and moved with {@code bubbles}' fluid, if it is not null. */
    Caustics(Accelerator accelerator, ResidentBuffer mass, int nx, int ny, int nz, double restMass, int map,
             int photons, Bubbles.Source bubbles) {
        this(accelerator, mass, nx, ny, nz, restMass, map, photons, bubbles, null);
    }

    /**
     * As above, and the water thrown clear ({@link Spray}), gathered from {@code spray}'s parcels and kept after the
     * bubbles, if it is not null.
     */
    Caustics(Accelerator accelerator, ResidentBuffer mass, int nx, int ny, int nz, double restMass, int map,
             int photons, Bubbles.Source bubbles, Spray.Source spray) {
        this.bubbles = bubbles;
        this.spray = spray;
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
        int faceTexels = 3 * 6 * FACE * FACE;
        faceCounts = accelerator.allocate(I32, faceTexels);
        int wallTexels = 3 * 4 * WALL_MAP * WALL_MAP;
        wallCounts = accelerator.allocate(I32, wallTexels);
        shown = accelerator.allocate(F32, words());

        blurred = accelerator.allocate(F32, nx * ny * nz);
        KernelHandle grid = register(gridKernel(), List.of(
                column("gm", 0, F32, nx * ny * nz), column("blurred", 1, F32, nx * ny * nz)));
        KernelHandle surface = register(heightsKernel(restMass), List.of(
                column("gm", 0, F32, nx * ny * nz), column("height", 1, F32, columns),
                column("shown", 2, F32, words()), column("params", 3, F32, PARAM_WORDS)));
        KernelHandle fill = register(fillKernel(), List.of(
                column("height", 0, F32, columns), column("filled", 1, F32, columns)));
        KernelHandle blur = register(smoothKernel(), List.of(
                column("height", 0, F32, columns), column("smooth", 1, F32, columns)));
        KernelHandle clear = register(clearKernel(), List.of(column("count", 0, I32, texels)));
        KernelHandle clearFaces = register(clearKernel(), List.of(column("count", 0, I32, faceTexels)));
        KernelHandle clearWalls = register(clearKernel(), List.of(column("count", 0, I32, wallTexels)));
        KernelHandle trace = register(photonKernel(), List.of(
                column("smooth", 0, F32, columns), column("params", 1, F32, PARAM_WORDS),
                column("count", 2, I32, texels), column("faceCount", 3, I32, faceTexels),
                column("wallCount", 4, I32, wallTexels)));
        KernelHandle resolve = register(resolveKernel(), List.of(
                column("count", 0, I32, texels), column("shown", 1, F32, words())));
        KernelHandle resolveFaces = register(faceResolveKernel(), List.of(
                column("faceCount", 0, I32, faceTexels), column("params", 1, F32, PARAM_WORDS),
                column("shown", 2, F32, words())));
        KernelHandle resolveWalls = register(wallResolveKernel(), List.of(
                column("wallCount", 0, I32, wallTexels), column("params", 1, F32, PARAM_WORDS),
                column("shown", 2, F32, words())));
        DispatchSequence.Builder steps = accelerator.sequence()
                .dispatch(grid, List.of(mass, blurred), nx * ny * nz)
                .dispatch(surface, List.of(blurred, heights, shown, params), columns);
        // The solid's columns filled from the water's edge in, a column a pass, there and back, ending in heights.
        for (int pass = 0; pass < fillPasses(nx, nz); pass++) {
            steps.dispatch(fill, pass % 2 == 0 ? List.of(heights, smooth) : List.of(smooth, heights), columns);
        }
        steps.dispatch(blur, List.of(heights, smooth), columns);
        if (bubbles != null) {
            // The bubbles, on the surface the light is traced from, kept after the light.
            int cap = bubbles.cap();
            int particles = bubbles.particles();
            int nodes = nx * ny * nz;
            counter = accelerator.allocate(I32, 1);
            state = accelerator.allocate(F32, cap * Bubbles.STATE);
            traits = accelerator.allocateReadout(F32, cap * Bubbles.TRAIT);
            traits.poke(Bubbles.traits(cap, 1));
            bubbleParams = accelerator.allocateReadout(F32, Bubbles.PARAMS);
            heads = accelerator.allocate(I32, columns);
            next = accelerator.allocate(I32, cap);
            contacts = accelerator.allocate(I32, cap * Bubbles.MOST_CONTACTS);
            choice = accelerator.allocate(I32, cap);
            List<KernelColumn> spawnColumns = new ArrayList<>(List.of(column("smooth", 0, F32, columns),
                    column("state", 1, F32, cap * Bubbles.STATE), column("traits", 2, F32, cap * Bubbles.TRAIT),
                    column("counter", 3, I32, 1), column("bubbleParams", 4, F32, Bubbles.PARAMS)));
            for (int k = 0; k < Bubbles.PARTICLE.length; k++) {
                spawnColumns.add(column(Bubbles.PARTICLE[k], 5 + k, F32, particles));
            }
            KernelHandle spawn = register(Bubbles.spawn(nx, nz, particles, cap), spawnColumns);
            KernelHandle move = register(Bubbles.move(nx, ny, nz, cap, 4, PARAM_WORDS - 1), List.of(
                    column("smooth", 0, F32, columns), column("state", 1, F32, cap * Bubbles.STATE),
                    column("traits", 2, F32, cap * Bubbles.TRAIT), column("bubbleParams", 3, F32, Bubbles.PARAMS),
                    column("gu", 4, F32, nodes), column("gv", 5, F32, nodes), column("gw", 6, F32, nodes),
                    column("params", 7, F32, PARAM_WORDS)));
            KernelHandle clearHeads = register(clearKernel(), List.of(column("count", 0, I32, columns)));
            KernelHandle insert = register(Bubbles.insert(nx, nz, cap), List.of(
                    column("state", 0, F32, cap * Bubbles.STATE), column("heads", 1, I32, columns),
                    column("next", 2, I32, cap)));
            List<KernelColumn> pairColumns = List.of(
                    column("state", 0, F32, cap * Bubbles.STATE), column("heads", 1, I32, columns),
                    column("next", 2, I32, cap), column("traits", 3, F32, cap * Bubbles.TRAIT),
                    column("bubbleParams", 4, F32, Bubbles.PARAMS),
                    column("contacts", 5, I32, cap * Bubbles.MOST_CONTACTS), column("params", 6, F32, PARAM_WORDS));
            KernelHandle pull = register(Bubbles.interact(nx, nz, cap, true, 4, PARAM_WORDS - 1), pairColumns);
            KernelHandle separate = register(Bubbles.interact(nx, nz, cap, false, 4, PARAM_WORDS - 1), pairColumns);
            KernelHandle contactThere = register(Bubbles.contact(nx, nz, cap, 5, 7), pairColumns);
            KernelHandle contactBack = register(Bubbles.contact(nx, nz, cap, 7, 5), pairColumns);
            KernelHandle apply = register(Bubbles.apply(nx, nz, cap, 4, PARAM_WORDS - 1), List.of(
                    column("smooth", 0, F32, columns), column("state", 1, F32, cap * Bubbles.STATE),
                    column("traits", 2, F32, cap * Bubbles.TRAIT), column("bubbleParams", 3, F32, Bubbles.PARAMS),
                    column("params", 4, F32, PARAM_WORDS)));
            KernelHandle publish = register(Bubbles.publish(cap, words(nx, ny, nz, map), columns), List.of(
                    column("state", 0, F32, cap * Bubbles.STATE), column("traits", 1, F32, cap * Bubbles.TRAIT),
                    column("bubbleParams", 2, F32, Bubbles.PARAMS), column("shown", 3, F32, words()),
                    column("smooth", 4, F32, columns)));
            List<ResidentBuffer> spawnBuffers = new ArrayList<>(List.of(smooth, state, traits, counter, bubbleParams));
            spawnBuffers.addAll(bubbles.particleBuffers());
            List<ResidentBuffer> moveBuffers = new ArrayList<>(List.of(smooth, state, traits, bubbleParams));
            moveBuffers.addAll(bubbles.grid());
            moveBuffers.add(params);
            KernelHandle release = register(Bubbles.release(cap), List.of(
                    column("state", 0, F32, cap * Bubbles.STATE), column("traits", 1, F32, cap * Bubbles.TRAIT),
                    column("counter", 2, I32, 1), column("bubbleParams", 3, F32, Bubbles.PARAMS)));
            steps.dispatch(spawn, spawnBuffers, particles)
                    .dispatch(release, List.of(state, traits, counter, bubbleParams), Bubbles.MOST_RELEASED)
                    .dispatch(move, moveBuffers, cap);
            for (int pass = 0; pass < Bubbles.SUBSTEPS; pass++) {
                steps.dispatch(clearHeads, List.of(heads), columns)
                        .dispatch(insert, List.of(state, heads, next), cap)
                        .dispatch(pull, List.of(state, heads, next, traits, bubbleParams, contacts, params), cap);
                for (int again = 0; again < Bubbles.CONTACTS; again++) {
                    steps.dispatch(again % 2 == 0 ? contactThere : contactBack,
                            List.of(state, heads, next, traits, bubbleParams, contacts, params), cap);
                }
                steps.dispatch(apply, List.of(smooth, state, traits, bubbleParams, params), cap);
                for (int again = 0; again < Bubbles.SEPARATIONS; again++) {
                    steps.dispatch(separate, List.of(state, heads, next, traits, bubbleParams, contacts, params), cap)
                            .dispatch(apply, List.of(smooth, state, traits, bubbleParams, params), cap);
                }
            }
            // Then the floating bubbles touching may merge, each pair choosing the other, from the last round's contacts.
            KernelHandle choose = register(Bubbles.choose(cap), List.of(
                    column("state", 0, F32, cap * Bubbles.STATE), column("contacts", 1, I32, cap * Bubbles.MOST_CONTACTS),
                    column("choice", 2, I32, cap), column("bubbleParams", 3, F32, Bubbles.PARAMS)));
            KernelHandle merge = register(Bubbles.merge(cap), List.of(
                    column("state", 0, F32, cap * Bubbles.STATE), column("choice", 1, I32, cap)));
            steps.dispatch(choose, List.of(state, contacts, choice, bubbleParams), cap)
                    .dispatch(merge, List.of(state, choice), cap);
            steps.dispatch(publish, List.of(state, traits, bubbleParams, shown, smooth), Math.max(cap, columns));
            KernelHandle empty = register(Bubbles.empty(cap * Bubbles.STATE),
                    List.of(column("state", 0, F32, cap * Bubbles.STATE)));
            KernelHandle clearCounter = register(clearKernel(), List.of(column("count", 0, I32, 1)));
            emptied = accelerator.sequence()
                    .dispatch(empty, List.of(state), cap * Bubbles.STATE)
                    .dispatch(clearCounter, List.of(counter), 1)
                    .build();
            emptied.run().await();
        } else {
            counter = null;
            state = null;
            traits = null;
            bubbleParams = null;
            heads = null;
            next = null;
            contacts = null;
            choice = null;
            emptied = null;
        }
        if (spray != null) {
            // The parcels flying now, gathered after the bubbles.
            int cap = spray.cap();
            int offset = words(nx, ny, nz, map) + Bubbles.words(bubbles(), columns);
            sprayCounter = accelerator.allocate(I32, 1);
            sprayParams = accelerator.allocateReadout(F32, 1);
            sprayParams.poke(new int[] {Float.floatToRawIntBits((float) cell)});
            KernelHandle clearSpray = register(Spray.clear(cap, offset), List.of(
                    column("shown", 0, F32, words()), column("counter", 1, I32, 1)));
            List<KernelColumn> gatherColumns = new ArrayList<>();
            for (int k = 0; k < Spray.PARCEL.length; k++) {
                gatherColumns.add(column(Spray.PARCEL[k], k, F32, spray.particles()));
            }
            gatherColumns.add(column("shown", Spray.PARCEL.length, F32, words()));
            gatherColumns.add(column("counter", Spray.PARCEL.length + 1, I32, 1));
            gatherColumns.add(column("sprayParams", Spray.PARCEL.length + 2, F32, 1));
            KernelHandle gather = register(Spray.gather(cap, offset, restMass), gatherColumns);
            List<ResidentBuffer> gatherBuffers = new ArrayList<>(spray.buffers());
            gatherBuffers.add(shown);
            gatherBuffers.add(sprayCounter);
            gatherBuffers.add(sprayParams);
            steps.dispatch(clearSpray, List.of(shown, sprayCounter), cap)
                    .dispatch(gather, gatherBuffers, spray.particles());
        } else {
            sprayCounter = null;
            sprayParams = null;
        }
        sequence = steps
                .dispatch(clear, List.of(counts), texels)
                .dispatch(clearFaces, List.of(faceCounts), faceTexels)
                .dispatch(clearWalls, List.of(wallCounts), wallTexels)
                .dispatch(trace, List.of(smooth, params, counts, faceCounts, wallCounts), photons * photons)
                .dispatch(resolve, List.of(counts, shown), texels)
                .dispatch(resolveFaces, List.of(faceCounts, params, shown), faceTexels)
                .dispatch(resolveWalls, List.of(wallCounts, params, shown), wallTexels)
                .build();
    }

    /**
     * The words a step takes kept with its light: the grid; three maps of {@code map × map}, red's, green's, blue's;
     * the run's parameters in {@link #PARAM_SLOT} words; then the solid's faces, {@code FACE × FACE} texels each, six
     * faces (−x, +x, −y, +y, −z, +z, in its own frame) a channel, three channels.
     */
    public static int words(int nx, int ny, int nz, int map) {
        return wallsOffset(nx, ny, nz, map) + 3 * 4 * WALL_MAP * WALL_MAP;
    }

    /** Where the walls' maps are kept, after the solid's faces. */
    static int wallsOffset(int nx, int ny, int nz, int map) {
        return paramsOffset(nx, ny, nz, map) + PARAM_SLOT + 3 * 6 * FACE * FACE;
    }

    /** Where the run's parameters are kept, after the grid and the floor's maps. */
    static int paramsOffset(int nx, int ny, int nz, int map) {
        return nx * ny * nz + 3 * map * map;
    }

    /** The words this keeps a step in. */
    public int words() {
        return words(nx, ny, nz, map)
                + (bubbles != null ? Bubbles.words(bubbles.cap(), nx * nz) : 0)
                + (spray != null ? Spray.words(spray.cap()) : 0);
    }

    /** How many parcels of thrown water this keeps at most, after the bubbles: none if it keeps none. */
    public int spray() {
        return spray != null ? spray.cap() : 0;
    }

    /**
     * The thrown water as the last run left it, as it is shown: {@link Spray#SHOWN} words an entry, an empty one's
     * drop radius zero. A readback, for tests.
     */
    float[] shownSpray() {
        if (last != null) {
            last.await();
        }
        int[] words = shown.read();
        int offset = words(nx, ny, nz, map) + Bubbles.words(bubbles(), nx * nz) + Spray.HEADER;
        float[] out = new float[Spray.SHOWN * spray.cap()];
        for (int k = 0; k < out.length; k++) {
            out[k] = Float.intBitsToFloat(words[offset + k]);
        }
        return out;
    }

    /** Texels along a side of the floor's map. */
    public int map() {
        return map;
    }

    /** How many bubbles this keeps at most, after the light: none if it keeps none. */
    public int bubbles() {
        return bubbles != null ? bubbles.cap() : 0;
    }

    /** Every bubble gone, as when the water is put back still. Waits for the last run first. */
    public void emptyBubbles() {
        if (emptied == null) {
            return;
        }
        if (last != null) {
            last.await();
        }
        emptied.run().await();
    }

    /**
     * As {@link #run(double, double, double, double, Solid, double)}, after {@code seconds} of the fluid's time: the
     * bubbles made in it, moved through it, and burst in it. Zero moves none, which is what a light worked out again on a
     * held world asks.
     */
    public void run(double sunX, double sunY, double sunZ, double dispersion, Solid solid, double metres,
                    double seconds) {
        if (bubbleParams != null) {
            if (last != null) {
                last.await();
            }
            // The air let out of the floor in these seconds: whole bubbles, the rest owed to the next run.
            owed += airRate * seconds;
            int released = (int) Math.min(Bubbles.MOST_RELEASED, Math.floor(owed));
            owed = Math.min(owed - released, 1);
            bubbleParams.poke(new int[] {Float.floatToRawIntBits((float) seconds),
                    Float.floatToRawIntBits((float) metres), Float.floatToRawIntBits(runs++ & 0xffffff),
                    Float.floatToRawIntBits(physics), Float.floatToRawIntBits((float) (airX / metres)),
                    Float.floatToRawIntBits((float) (airZ / metres)), Float.floatToRawIntBits(released),
                    Float.floatToRawIntBits((float) (airSpread / metres))});
        }
        run(sunX, sunY, sunZ, dispersion, solid, metres);
    }

    /**
     * Air let out of the pool's floor, as from an air stone, from the next run on: {@code perSecond} bubbles a second of
     * the fluid's time, each its slot's size, from a disc {@code spread} metres across around {@code (x, z)}, in metres
     * in the contract's frame, as the solid is. They rise from there ({@link Bubbles#release}). None for zero.
     */
    public void air(double x, double z, double spread, double perSecond) {
        airX = x;
        airZ = z;
        airSpread = spread / 2;
        airRate = Math.max(0, perSecond);
        if (airRate == 0) {
            owed = 0;
        }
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
        if (bubbleParams != null && runs == 0) {
            // Bubbles that are never given time move nowhere, but are shown at the right size.
            bubbleParams.poke(new int[] {0, Float.floatToRawIntBits((float) metres), 0, 0, 0, 0, 0, 0});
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
        if (sprayParams != null) {
            sprayParams.poke(new int[] {Float.floatToRawIntBits((float) metres)});
        }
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

    /** The surface's height a column, smoothed, as the last run traced it, in nodes: a readback, for tests. */
    float[] surface() {
        if (last != null) {
            last.await();
        }
        int[] words = smooth.read();
        float[] out = new float[words.length];
        for (int k = 0; k < out.length; k++) {
            out[k] = Float.intBitsToFloat(words[k]);
        }
        return out;
    }

    /** The walls' light as the last run left it, in the order {@link #words} keeps it: a readback, for tests. */
    float[] wallLight() {
        if (last != null) {
            last.await();
        }
        int[] words = shown.read();
        int offset = wallsOffset(nx, ny, nz, map);
        float[] out = new float[words.length - offset];
        for (int k = 0; k < out.length; k++) {
            out[k] = Float.intBitsToFloat(words[offset + k]);
        }
        return out;
    }

    /** The solid's faces' light as the last run left it, in the order {@link #words} keeps it: a readback, for tests. */
    float[] faceLight() {
        if (last != null) {
            last.await();
        }
        int[] words = shown.read();
        int offset = paramsOffset(nx, ny, nz, map) + PARAM_SLOT;
        float[] out = new float[words.length - offset];
        for (int k = 0; k < out.length; k++) {
            out[k] = Float.intBitsToFloat(words[offset + k]);
        }
        return out;
    }

    /**
     * The bubbles as the last run left them, as they are shown: {@link Bubbles#SHOWN} words a slot, {@code x, y, z} and
     * the radius in nodes, zero for an empty slot. A readback, for tests.
     */
    float[] shownBubbles() {
        if (last != null) {
            last.await();
        }
        int[] words = shown.read();
        int offset = words(nx, ny, nz, map) + Bubbles.HEADER;
        float[] out = new float[Bubbles.SHOWN * bubbles.cap()];
        for (int k = 0; k < out.length; k++) {
            out[k] = Float.intBitsToFloat(words[offset + k]);
        }
        return out;
    }

    /** Which of the bubbles' physics is on from the next run: bursting, merging. For tests, which hold one still. */
    void bubblePhysics(boolean burst, boolean merge) {
        physics = (burst ? Bubbles.BURST : 0) | (merge ? Bubbles.MERGE : 0);
    }

    /** The bubbles put where {@code values} has them, {@link Bubbles#STATE} floats a slot from the first: for tests. */
    void placeBubbles(float[] values) {
        if (last != null) {
            last.await();
        }
        int[] words = new int[values.length];
        for (int k = 0; k < words.length; k++) {
            words[k] = Float.floatToRawIntBits(values[k]);
        }
        state.write(words);
    }

    /** The bubbles' state as the last run left it, {@link Bubbles#STATE} words a slot: a readback, for tests. */
    float[] bubbleState() {
        if (last != null) {
            last.await();
        }
        int[] words = state.read();
        float[] out = new float[words.length];
        for (int k = 0; k < out.length; k++) {
            out[k] = Float.intBitsToFloat(words[k]);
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
        for (ResidentBuffer buffer : List.of(params, blurred, heights, smooth, counts, faceCounts, wallCounts, shown)) {
            buffer.close();
        }
        for (ResidentBuffer buffer : java.util.Arrays.asList(counter, state, traits, bubbleParams, heads, next, choice,
                contacts, sprayCounter, sprayParams)) {
            if (buffer != null) {
                buffer.close();
            }
        }
        if (emptied != null) {
            emptied.close();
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
     * One invocation a node: the grid smoothed once, a 3 × 3 × 3 binomial, for the picture and the light alike. The
     * particles leave a grain in the node masses that the surface's normals carry, a wobble finer than any wave the grid
     * holds, which the refracted floor and the floor's light both showed, changing every step. A node inside the walls
     * reads its neighbours held inside the walls and above the floor, so neither thins the water beside them; a node of
     * the walls or the floor is copied as it is.
     */
    private Function gridKernel() {
        Buffer gm = new Buffer("gm", 0, F32);
        Buffer out = new Buffer("blurred", 1, F32);
        int[] binomial = {1, 2, 1};
        int lo = (int) LINING;
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(lt(v(c), i(nx * ny * nz)), t -> {
            LocalVar x = t.let("x", mod(v(c), i(nx)));
            LocalVar y = t.let("y", mod(div(v(c), i(nx)), i(ny)));
            LocalVar z = t.let("z", div(v(c), i(nx * ny)));
            LocalVar value = t.let("value", load(gm, v(c)));
            Expr interior = and(and(and(not(lt(v(x), i(lo))), not(gt(v(x), i(nx - 1 - lo)))),
                    and(not(lt(v(z), i(lo))), not(gt(v(z), i(nz - 1 - lo))))), not(lt(v(y), i(lo))));
            t.when(interior, s -> {
                Expr sum = f(0);
                for (int dx = -1; dx <= 1; dx++) {
                    for (int dy = -1; dy <= 1; dy++) {
                        for (int dz = -1; dz <= 1; dz++) {
                            Expr xx = Body.clamp(add(toFloat(v(x)), f(dx)), f(lo), f(nx - 1 - lo));
                            Expr yy = Body.clamp(add(toFloat(v(y)), f(dy)), f(lo), f(ny - 1));
                            Expr zz = Body.clamp(add(toFloat(v(z)), f(dz)), f(lo), f(nz - 1 - lo));
                            double w = binomial[dx + 1] * binomial[dy + 1] * binomial[dz + 1] / 64.0;
                            sum = add(sum, mul(f(w), load(gm, toInt(add(mul(add(mul(zz, f(ny)), yy), f(nx)), xx)))));
                        }
                    }
                }
                s.set(value, sum);
            });
            t.store(out, v(c), v(value));
        });
        return new Function("causticsGrid", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /**
     * One invocation a column: the grid's column copied to where it is kept, and the height of the topmost crossing of
     * half of rest, or the floor's for a dry column.
     */
    private Function heightsKernel(double restMass) {
        Buffer gm = new Buffer("gm", 0, F32);
        Buffer height = new Buffer("height", 1, F32);
        Buffer kept = new Buffer("shown", 2, F32);
        Buffer param = new Buffer("params", 3, F32);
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
            LocalVar surface = t.let("surface", max(v(top), f(LINING)));
            // Where the solid is in the water, the crossing a column finds is the solid's underside, not a surface:
            // marked, for the fill to carry the water's level in from around.
            Box box = Box.load(t, param, 4);
            t.when(and(gt(load(param, i(PARAM_WORDS - 1)), f(0.5)),
                    box.contains(t, "in", toFloat(v(col)), v(surface), toFloat(v(row)), COVERED_MARGIN)),
                    s -> s.set(surface, f(COVERED)));
            // So is the column next to a wall, and the walls': the grid holds less mass beside a wall than the water
            // there has, so the crossing there sits up to a node and a half low, a groove along every wall that
            // would focus the light into bright lines at the walls' feet.
            int edge = (int) LINING + 1;
            t.when(or(or(not(gt(v(col), i(edge))), not(lt(v(col), i(nx - 1 - edge)))),
                    or(not(gt(v(row), i(edge))), not(lt(v(row), i(nz - 1 - edge))))),
                    s -> s.set(surface, f(COVERED)));
            t.store(height, v(c), v(surface));
        });
        return new Function("causticsHeights", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /** Passes of {@link #fillKernel} that reach any column from the water's edge: an even number, ending where begun. */
    static int fillPasses(int nx, int nz) {
        int reach = (Math.max(nx, nz) + 1) / 2;
        return reach + reach % 2;
    }

    /**
     * One invocation a column, one pass of filling the solid's columns from the water's edge in: a column with a
     * height keeps it; a marked one takes the mean of its marked-free neighbours of the 3 × 3 around, or stays marked
     * if it has none yet. Enough passes carry the water's level under the whole solid, so a photon's bicubic near the
     * solid, which reads two columns in, never reads a height that is not the water's.
     */
    private Function fillKernel() {
        Buffer height = new Buffer("height", 0, F32);
        Buffer out = new Buffer("filled", 1, F32);
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(lt(v(c), i(nx * nz)), t -> {
            LocalVar centre = t.let("centre", load(height, v(c)));
            LocalVar filled = t.let("filled", v(centre));
            t.when(lt(v(centre), f(COVERED / 2)), covered -> {
                LocalVar col = covered.let("col", toFloat(mod(v(c), i(nx))));
                LocalVar row = covered.let("row", toFloat(div(v(c), i(nx))));
                LocalVar sum = covered.let("sum", f(0));
                LocalVar count = covered.let("count", f(0));
                for (int a = -1; a <= 1; a++) {
                    for (int d = -1; d <= 1; d++) {
                        Expr x = inside(add(v(col), f(a)), nx);
                        Expr z = inside(add(v(row), f(d)), nz);
                        LocalVar h = covered.let("h" + (a + 1) + (d + 1), load(height, toInt(add(mul(z, f(nx)), x))));
                        covered.when(gt(v(h), f(COVERED / 2)), s -> {
                            s.set(sum, add(v(sum), v(h)));
                            s.set(count, add(v(count), f(1)));
                        });
                    }
                }
                covered.when(gt(v(count), f(0)), s -> s.set(filled, div(v(sum), v(count))));
            });
            t.store(out, v(c), v(filled));
        });
        return new Function("causticsFill", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /**
     * One invocation a column: a 3 × 3 binomial of the heights, the columns held inside the walls. A column still
     * marked, where no water was anywhere to fill it from, is the floor.
     */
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
                    Expr h = max(load(height, toInt(add(mul(z, f(nx)), x))), f(LINING));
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
        Buffer faceCount = new Buffer("faceCount", 3, I32);
        Buffer wallCount = new Buffer("wallCount", 4, I32);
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
                // How far this colour goes to each wall it heads for, and which wall it reaches first; none, far.
                double hiX = nx - 1 - LINING;
                double hiZ = nz - 1 - LINING;
                LocalVar toX = t.let(k + "toX", f(1e9));
                t.when(lt(v(ux), f(-1e-5)), s -> s.set(toX, div(sub(f(LINING), v(x)), v(ux))));
                t.when(gt(v(ux), f(1e-5)), s -> s.set(toX, div(sub(f(hiX), v(x)), v(ux))));
                LocalVar toZ = t.let(k + "toZ", f(1e9));
                t.when(lt(v(uz), f(-1e-5)), s -> s.set(toZ, div(sub(f(LINING), v(z)), v(uz))));
                t.when(gt(v(uz), f(1e-5)), s -> s.set(toZ, div(sub(f(hiZ), v(z)), v(uz))));
                LocalVar toWall = t.let(k + "toWall", max(min(v(toX), v(toZ)), f(0)));
                LocalVar reach = t.let(k + "reach", min(v(down), v(toWall)));
                // The way down, this colour's: a photon that meets the solid first lands on the face it meets, and
                // not on the floor.
                Box.Hit hit = box.enter(t, k + "down", v(x), v(y), v(z), v(ux), v(uy), v(uz));
                Expr meets = and(and(gt(v(solid), f(0.5)), gt(hit.near(), f(0))),
                        and(not(lt(hit.far(), hit.near())), lt(hit.near(), v(reach))));
                t.when(meets, s -> {
                    LocalVar onFace = s.let(k + "onFace", mul(v(lit), new Expr.MathCall(MathFn.EXP, F32,
                            List.of(mul(f(-absorb), hit.near())))));
                    splatOnFace(s, k, faceCount, ch, box, hit, v(onFace));
                    s.set(light, f(0));
                });
                // A photon that reaches a wall before the floor lands on that wall.
                t.when(and(lt(v(toWall), v(down)), gt(v(light), f(0))), s -> {
                    LocalVar onWall = s.let(k + "onWall", mul(v(lit), new Expr.MathCall(MathFn.EXP, F32,
                            List.of(mul(f(-absorb), v(toWall))))));
                    LocalVar atX = s.let(k + "atX", add(v(x), mul(v(ux), v(toWall))));
                    LocalVar atY = s.let(k + "atY", add(v(y), mul(v(uy), v(toWall))));
                    LocalVar atZ = s.let(k + "atZ", add(v(z), mul(v(uz), v(toWall))));
                    LocalVar wall = s.let(k + "wall", f(2));
                    LocalVar alongWall = s.let(k + "alongWall", v(atX));
                    s.when(gt(v(uz), f(0)), xw -> xw.set(wall, f(3)));
                    s.when(lt(v(toX), v(toZ)), xw -> {
                        xw.set(wall, f(0));
                        xw.when(gt(v(ux), f(0)), hi -> hi.set(wall, f(1)));
                        xw.set(alongWall, v(atZ));
                    });
                    splatOnWall(s, k, wallCount, ch, v(wall), v(alongWall), v(atY), v(onWall));
                    s.set(light, f(0));
                });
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

    /**
     * A photon's {@code light} onto the face of the box it met: the face is the slab the hit point is farthest out on,
     * for its size, and the texel is where on that face, along the next axis and the one after, bilinear.
     */
    private static void splatOnFace(Body b, String k, Buffer faceCount, int channel, Box box, Box.Hit hit,
                                    Expr light) {
        Expr[] half = box.half();
        LocalVar[] at = new LocalVar[3];
        LocalVar[] out = new LocalVar[3];
        for (int a = 0; a < 3; a++) {
            at[a] = b.let(k + "fa" + a, add(hit.r()[a], mul(hit.d()[a], hit.near())));
            out[a] = b.let(k + "fo" + a, div(Body.abs(v(at[a])), half[a]));
        }
        Expr[] on = {
                and(not(lt(v(out[0]), v(out[1]))), not(lt(v(out[0]), v(out[2])))),
                and(lt(v(out[0]), v(out[1])), not(lt(v(out[1]), v(out[2])))),
                and(lt(v(out[0]), v(out[2])), lt(v(out[1]), v(out[2])))};
        LocalVar q = b.let(k + "fq", mul(light, f(SCALE)));
        for (int a = 0; a < 3; a++) {
            final int axis = a;
            b.when(on[a], s -> {
                String n = k + "f" + axis;
                int ua = (axis + 1) % 3;
                int va = (axis + 2) % 3;
                LocalVar face = s.let(n + "face", f(2 * axis));
                s.when(gt(v(at[axis]), f(0)), p -> p.set(face, f(2 * axis + 1)));
                LocalVar mu = s.let(n + "u", Body.clamp(sub(mul(add(div(v(at[ua]), half[ua]), f(1)), f(FACE / 2.0)),
                        f(0.5)), f(0), f(FACE - 1.001)));
                LocalVar mv = s.let(n + "v", Body.clamp(sub(mul(add(div(v(at[va]), half[va]), f(1)), f(FACE / 2.0)),
                        f(0.5)), f(0), f(FACE - 1.001)));
                LocalVar cu = s.let(n + "cu", floor(v(mu)));
                LocalVar cv = s.let(n + "cv", floor(v(mv)));
                LocalVar au = s.let(n + "au", sub(v(mu), v(cu)));
                LocalVar av = s.let(n + "av", sub(v(mv), v(cv)));
                LocalVar base = s.let(n + "base", add(toInt(add(add(mul(v(face), f(FACE * FACE)),
                        mul(v(cv), f(FACE))), v(cu))), i(channel * 6 * FACE * FACE)));
                Expr[][] share = {
                        {mul(sub(f(1), v(au)), sub(f(1), v(av))), mul(v(au), sub(f(1), v(av)))},
                        {mul(sub(f(1), v(au)), v(av)), mul(v(au), v(av))}};
                for (int r = 0; r < 2; r++) {
                    for (int c = 0; c < 2; c++) {
                        s.atomic(AtomicOp.ADD, faceCount, add(v(base), i(r * FACE + c)),
                                toInt(add(mul(v(q), share[r][c]), f(0.5))));
                    }
                }
            });
        }
    }

    /**
     * A photon's {@code light} onto wall {@code wall} (−x, +x, −z, +z) at {@code along} (the wall's own horizontal
     * coordinate: {@code z} on an {@code x} wall, {@code x} on a {@code z} wall) and height {@code up}, both in nodes,
     * bilinear into that wall's map.
     */
    private void splatOnWall(Body b, String k, Buffer wallCount, int channel, Expr wall, Expr along, Expr up,
                             Expr light) {
        double span = Math.max(nx, nz) - 1 - 2 * LINING;
        double rise = ny - 1 - LINING;
        LocalVar mu = b.let(k + "wu", Body.clamp(sub(mul(sub(along, f(LINING)), f(WALL_MAP / span)), f(0.5)), f(0),
                f(WALL_MAP - 1.001)));
        LocalVar mv = b.let(k + "wv", Body.clamp(sub(mul(sub(up, f(LINING)), f(WALL_MAP / rise)), f(0.5)), f(0),
                f(WALL_MAP - 1.001)));
        LocalVar cu = b.let(k + "wcu", floor(v(mu)));
        LocalVar cv = b.let(k + "wcv", floor(v(mv)));
        LocalVar au = b.let(k + "wau", sub(v(mu), v(cu)));
        LocalVar av = b.let(k + "wav", sub(v(mv), v(cv)));
        LocalVar base = b.let(k + "wbase", add(toInt(add(add(mul(wall, f(WALL_MAP * WALL_MAP)),
                mul(v(cv), f(WALL_MAP))), v(cu))), i(channel * 4 * WALL_MAP * WALL_MAP)));
        LocalVar q = b.let(k + "wq", mul(light, f(SCALE)));
        Expr[][] share = {
                {mul(sub(f(1), v(au)), sub(f(1), v(av))), mul(v(au), sub(f(1), v(av)))},
                {mul(sub(f(1), v(au)), v(av)), mul(v(au), v(av))}};
        for (int r = 0; r < 2; r++) {
            for (int c = 0; c < 2; c++) {
                b.atomic(AtomicOp.ADD, wallCount, add(v(base), i(r * WALL_MAP + c)),
                        toInt(add(mul(v(q), share[r][c]), f(0.5))));
            }
        }
    }

    /**
     * One invocation a texel of the walls' maps: its count as light, where 1 is the open sun on a wall square to it,
     * after the solid's faces.
     */
    private Function wallResolveKernel() {
        Buffer count = new Buffer("wallCount", 0, I32);
        Buffer param = new Buffer("params", 1, F32);
        Buffer kept = new Buffer("shown", 2, F32);
        int wallsAt = wallsOffset(nx, ny, nz, map);
        double spanX = nx - 1 - 2 * LINING;
        double spanZ = nz - 1 - 2 * LINING;
        double photonArea = spanX * spanZ / ((double) photons * photons);
        double texel = (Math.max(nx, nz) - 1 - 2 * LINING) / WALL_MAP * (ny - 1 - LINING) / WALL_MAP;
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(lt(v(c), i(3 * 4 * WALL_MAP * WALL_MAP)), t -> t.store(kept, add(v(c), i(wallsAt)),
                mul(mul(toFloat(load(count, v(c))), f(photonArea / SCALE / texel)), load(param, i(1)))));
        return new Function("causticsWalls", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /**
     * One invocation a texel of the box's faces: its count as light, where 1 is the open sun's on a face square to it,
     * after the floor's maps and the run's parameters; and the first invocations copy those parameters, so a picture
     * knows where the box stood and where the sun was for the light it reads.
     */
    private Function faceResolveKernel() {
        Buffer count = new Buffer("faceCount", 0, I32);
        Buffer param = new Buffer("params", 1, F32);
        Buffer kept = new Buffer("shown", 2, F32);
        int paramsAt = paramsOffset(nx, ny, nz, map);
        int facesAt = paramsAt + PARAM_SLOT;
        double spanX = nx - 1 - 2 * LINING;
        double spanZ = nz - 1 - 2 * LINING;
        // A photon stands for this much of the floor; its light is over the sun's height, so a flat floor reads 1.
        double photonArea = spanX * spanZ / ((double) photons * photons);
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(lt(v(c), i(PARAM_WORDS)), t -> t.store(kept, add(v(c), i(paramsAt)), load(param, v(c))));
        b.when(lt(v(c), i(3 * 6 * FACE * FACE)), t -> {
            LocalVar face = t.let("face", mod(div(v(c), i(FACE * FACE)), i(6)));
            LocalVar axis = t.let("axis", div(v(face), i(2)));
            // The face's two half extents across it: the next axis's and the one after's.
            LocalVar hu = t.let("hu", load(param, add(i(4 + 7), mod(add(v(axis), i(1)), i(3)))));
            LocalVar hv = t.let("hv", load(param, add(i(4 + 7), mod(add(v(axis), i(2)), i(3)))));
            LocalVar texel = t.let("texel", max(mul(mul(v(hu), v(hv)), f(4.0 / (FACE * FACE))), f(1e-6)));
            Expr light = mul(mul(toFloat(load(count, v(c))), f(photonArea / SCALE)),
                    div(load(param, i(1)), v(texel)));
            t.store(kept, add(v(c), i(facesAt)), light);
        });
        return new Function("causticsFaces", new Type.FunctionType(Type.VOID, List.of()), b.finish());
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
    record Box(Expr cx, Expr cy, Expr cz, Expr qx, Expr qy, Expr qz, Expr qw, Expr hx, Expr hy, Expr hz) {

        static Box load(Body b, Buffer param, int from) {
            Expr[] e = new Expr[10];
            String[] names = {"bcx", "bcy", "bcz", "bqx", "bqy", "bqz", "bqw", "bhx", "bhy", "bhz"};
            for (int k = 0; k < 10; k++) {
                e[k] = v(b.let(names[k], Body.load(param, i(from + k))));
            }
            return new Box(e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7], e[8], e[9]);
        }

        /**
         * Where the ray from {@code o} along {@code d} enters and leaves the box's slabs, in its frame: it meets the box
         * where {@code near ≤ far}, at {@code r + near·d}, from outside where {@code near > 0}.
         */
        record Hit(Expr near, Expr far, Expr[] r, Expr[] d) {
        }

        Hit enter(Body b, String name, Expr ox, Expr oy, Expr oz, Expr dx, Expr dy, Expr dz) {
            Expr[] r = rotate(b, name + "r", sub(ox, cx), sub(oy, cy), sub(oz, cz));
            Expr[] d = rotate(b, name + "d", dx, dy, dz);
            Expr[] half = half();
            Expr near = f(-1e9);
            Expr far = f(1e9);
            for (int a = 0; a < 3; a++) {
                LocalVar inv = b.let(name + "inv" + a, div(f(1), add(d[a], f(1e-7))));
                LocalVar t1 = b.let(name + "t1" + a, mul(sub(neg(half[a]), r[a]), v(inv)));
                LocalVar t2 = b.let(name + "t2" + a, mul(sub(half[a], r[a]), v(inv)));
                near = max(near, min(v(t1), v(t2)));
                far = min(far, max(v(t1), v(t2)));
            }
            return new Hit(v(b.let(name + "near", near)), v(b.let(name + "far", far)), r, d);
        }

        /** Whether the ray from {@code o} along {@code d} meets the box within {@code reach}: the slabs, in its frame. */
        Expr hits(Body b, String name, Expr ox, Expr oy, Expr oz, Expr dx, Expr dy, Expr dz, Expr reach) {
            Hit hit = enter(b, name, ox, oy, oz, dx, dy, dz);
            return and(not(lt(hit.far(), max(hit.near(), f(0)))), lt(hit.near(), reach));
        }

        Expr[] half() {
            return new Expr[] {hx, hy, hz};
        }

        /** Whether the point {@code p} is inside the box grown by {@code margin} on every side. */
        Expr contains(Body b, String name, Expr px, Expr py, Expr pz, double margin) {
            Expr[] r = rotate(b, name + "r", sub(px, cx), sub(py, cy), sub(pz, cz));
            Expr[] half = half();
            Expr inside = null;
            for (int a = 0; a < 3; a++) {
                Expr within = lt(Body.abs(r[a]), add(half[a], f(margin)));
                inside = inside == null ? within : and(inside, within);
            }
            return inside;
        }

        /** The point {@code p} in the box's own frame: its offset from the centre, turned into it. */
        Expr[] local(Body b, String name, Expr px, Expr py, Expr pz) {
            return rotate(b, name, sub(px, cx), sub(py, cy), sub(pz, cz));
        }

        /** A direction {@code v} in the box's frame back into the world's: turned by its quaternion. */
        Expr[] toWorld(Body b, String name, Expr x, Expr y, Expr z) {
            return turn(b, name, x, y, z, qx, qy, qz);
        }

        /** {@code v} into the box's frame: turned by the conjugate of its quaternion. */
        private Expr[] rotate(Body b, String name, Expr x, Expr y, Expr z) {
            return turn(b, name, x, y, z, neg(qx), neg(qy), neg(qz));
        }

        /** {@code v} turned by the quaternion {@code (u, w)}: {@code v + 2w(u × v) + 2u × (u × v)}. */
        private Expr[] turn(Body b, String name, Expr x, Expr y, Expr z, Expr ux, Expr uy, Expr uz) {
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
