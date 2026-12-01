package dev.vexelray.sim.fluid.gui;

import dev.supirvast.vastir.pass.Pass;
import dev.supirvast.vastir.tools.Accelerator;
import dev.supirvast.vastir.tools.DispatchSequence;
import dev.supirvast.vastir.tools.GpuContext;
import dev.supirvast.vastir.tools.PassRunner;
import dev.supirvast.vastir.tools.ResidentBuffer;
import dev.vexelray.gui.core.Feed;
import dev.vexelray.sim.core.coupling.Load;
import dev.vexelray.sim.core.coupling.Solid;
import dev.vexelray.sim.core.gui.FeedKeeper;
import dev.vexelray.sim.core.gui.Recording;
import dev.vexelray.sim.fluid.particle.Flip3;
import dev.vexelray.sim.fluid.particle.Flip3Step;
import dev.vexelray.sim.fluid.particle.Plastic3;
import dev.vexelray.sim.fluid.particle.Scatter;
import dev.vexelray.sim.fluid.particle.Sizes;

import java.util.ArrayList;
import java.util.List;

/**
 * A particle fluid in one walled three-dimensional box, stepped on resident buffers: {@link ParticleSimulation}'s
 * counterpart for {@link Flip3Step}. The step is run by a {@link PassRunner} that records it once, so a step is one
 * submission. It is not sorted, and of the two-dimensional step's extras it has only surface tension: no heat,
 * convection or budgeting yet. It has one of its own, a {@link Plastic3} material for slime.
 *
 * <p>Runs on the GPU when there is one and dispatch by dispatch on the CPU otherwise, through the same buffers, though the
 * CPU is far too slow to watch.
 *
 * <p>Owning-thread only, but for making one. That is slow — a few dozen kernels lowered, validated and compiled, and
 * every buffer allocated — so it is done in two halves: {@link #prepare} on any thread, then {@link
 * #ParticleSimulation3(Prepared)} on the owning one, which only clears the buffers. The other
 * constructors do both at once, for a caller with no frame to keep, such as a test.
 */
public final class ParticleSimulation3 implements AutoCloseable {

    private final Flip3Step step;
    private final boolean tension;
    private final boolean plastic;
    private final boolean sizes;
    private final Accelerator accelerator;
    private final PassRunner runner;
    /** The level of detail's target and then its passes, as one list. */
    private final List<Pass> lod;
    private long steps;
    /**
     * How often a sorted simulation (one with a solid) puts its particles back in cell order, in steps: a sort costs
     * about a step, and in that many steps still water slows by under one per cent.
     */
    static final int SORT_EVERY = 256;
    /** Steps since the last sort. */
    private int sinceSort;
    /**
     * How often a simulation with particles of varying size ({@link Sizes}) splits its stirred water and brings its calm
     * water back together, in steps: about 12 ms of the coupled demo's water. A call costs that demo about 0.74 ms, so
     * every 16 steps cost it 2.7 ms a world step and every 32 cost it 1.7 (2026-11-30).
     */
    public static final int SIZES_EVERY = 32;
    /** Steps since the sizes were last seen to. */
    private int sinceSizes;
    /** Whether steps have been submitted since the last wait for them: {@link #solid} writes where they read. */
    private boolean stepsInFlight;
    /** The smallest mass a particle was loaded with: what a particle that is not being thinned out holds at least. */
    private float nominalMass;

    /**
     * A simulation as far as it can be made off the owning thread: every kernel registered — lowered, validated and its
     * pipeline compiled — and every buffer allocated, but nothing submitted, so nothing waited for. Made by {@link
     * ParticleSimulation3#prepare} on any thread, and handed to the owning thread for {@link
     * ParticleSimulation3#ParticleSimulation3(Prepared)} to finish.
     *
     * <p>One that is never finished is {@linkplain #close closed} instead, on the owning thread, which frees what it made.
     */
    public static final class Prepared implements AutoCloseable {
        private final Flip3Step step;
        private final boolean tension;
        private final boolean plastic;
        private final boolean sizes;
        private final Accelerator accelerator;
        private final PassRunner runner;
        private final List<Pass> lod;
        private boolean taken;

        private Prepared(Flip3Step step, boolean tension, boolean plastic, boolean sizes, Accelerator accelerator,
                         PassRunner runner, List<Pass> lod) {
            this.step = step;
            this.tension = tension;
            this.plastic = plastic;
            this.sizes = sizes;
            this.accelerator = accelerator;
            this.runner = runner;
            this.lod = lod;
        }

        public int nx() {
            return step.nx;
        }

        public int particles() {
            return step.particles;
        }

        public boolean tension() {
            return tension;
        }

        public boolean plastic() {
            return plastic;
        }

        /** The simulation it becomes has it now; a second simulation cannot be made from it. */
        private void take() {
            if (taken) {
                throw new IllegalStateException("this preparation has already been made a simulation, or closed");
            }
            taken = true;
        }

        /** Frees what it made, unless a simulation has been made from it, which frees it in its turn. Idempotent. */
        @Override
        public void close() {
            if (!taken) {
                taken = true;
                runner.close();
                accelerator.close();
            }
        }
    }

    /**
     * Makes everything for a simulation that does not need the owning thread, on whichever thread calls it: a box of
     * {@code nx × ny × nz} nodes holding exactly {@code particles} particles, on {@code context} — an application's own
     * device, so that a picture of the state reads {@link #vkBuffer the buffers the kernels wrote} where they are.
     */
    public static Prepared prepare(GpuContext context, int nx, int ny, int nz, int particles, boolean tension) {
        return prepare(context, nx, ny, nz, particles, tension, false);
    }

    /** As above, and with a {@link Plastic3} stress on the particles if {@code plastic}. */
    public static Prepared prepare(GpuContext context, int nx, int ny, int nz, int particles, boolean tension,
                                   boolean plastic) {
        return prepare(Accelerator.on(context), nx, ny, nz, particles, tension, plastic);
    }

    /** As above, on a device of its own, made on first use. */
    public static Prepared prepare(int nx, int ny, int nz, int particles, boolean tension) {
        return prepare(nx, ny, nz, particles, tension, false);
    }

    /** As above, and with a {@link Plastic3} stress on the particles if {@code plastic}. */
    public static Prepared prepare(int nx, int ny, int nz, int particles, boolean tension, boolean plastic) {
        return prepare(new Accelerator(), nx, ny, nz, particles, tension, plastic);
    }

    /**
     * As above, with a solid in the fluid ({@link Flip3#gridWithSolid}), which the coupling moves ({@link #solid}) and
     * which the fluid tells what it did ({@link #load}). Water, with no surface tension and no plastic.
     */
    public static Prepared prepareWithSolid(GpuContext context, int nx, int ny, int nz, int particles) {
        return prepareWithSolid(context, nx, ny, nz, particles, false);
    }

    /**
     * As above, and with particles of varying size if {@code sizes} ({@link Sizes}): water that splits where it is stirred
     * and comes back together where it is calm, every {@link #SIZES_EVERY} steps. {@code particles} is then the slots,
     * which {@link #load} fills with the water and leaves the rest empty, with no mass, for splits to take; and the
     * sizes' parameters are {@link #sizes(int[])}'s.
     */
    public static Prepared prepareWithSolid(GpuContext context, int nx, int ny, int nz, int particles, boolean sizes) {
        return prepare(Accelerator.on(context), nx, ny, nz, particles, false, false, true, sizes);
    }

    private static Prepared prepare(Accelerator accelerator, int nx, int ny, int nz, int particles, boolean tension,
                                    boolean plastic) {
        return prepare(accelerator, nx, ny, nz, particles, tension, plastic, false, false);
    }

    private static Prepared prepare(Accelerator accelerator, int nx, int ny, int nz, int particles, boolean tension,
                                    boolean plastic, boolean solid, boolean sizes) {
        // Water with a solid in it is the coupled kind, which runs long and stirred, and uses no level of detail: sorted.
        Flip3Step step = new Flip3Step(nx, ny, nz, particles, tension, plastic, solid, solid, sizes);
        PassRunner runner = PassRunner.gpu(accelerator, step, Scatter.WORKGROUP, Scatter.SUBGROUP);
        List<Pass> lod = new ArrayList<>(step.lodTarget());
        lod.addAll(step.lod());
        runner.prepare(step.step());
        runner.prepare(lod);
        if (!step.solidLoad().isEmpty()) {
            runner.prepare(step.solidLoad());
        }
        if (!step.sort().isEmpty()) {
            runner.prepare(step.sort());
        }
        if (sizes) {
            runner.prepare(step.sizes());
        }
        return new Prepared(step, tension, plastic, sizes, accelerator, runner, List.copyOf(lod));
    }

    /**
     * A box of {@code nx × ny × nz} nodes holding exactly {@code particles} particles, on a device of its own —
     * for a run with no window, such as a test or a benchmark.
     */
    public ParticleSimulation3(int nx, int ny, int nz, int particles) {
        this(nx, ny, nz, particles, false);
    }

    /** As above, and with surface tension's passes if {@code tension}; its strength is {@code σ} in the parameters. */
    public ParticleSimulation3(int nx, int ny, int nz, int particles, boolean tension) {
        this(prepare(nx, ny, nz, particles, tension));
    }

    /**
     * The same, on a context somebody else made — an application's own device, so that a picture of the state
     * reads {@link #vkBuffer the buffers the kernels wrote} where they are, with no copy. The context is left
     * open by {@link #close()}, which frees only what this made; close this first, then the context.
     *
     * <p>Every call on this class is then on the context's thread, which for an application is the main one:
     * the device's queue is shared with whatever draws. An application should {@link #prepare} elsewhere instead.
     */
    public ParticleSimulation3(GpuContext context, int nx, int ny, int nz, int particles) {
        this(context, nx, ny, nz, particles, false);
    }

    /** As above, and with surface tension's passes if {@code tension}. */
    public ParticleSimulation3(GpuContext context, int nx, int ny, int nz, int particles, boolean tension) {
        this(prepare(context, nx, ny, nz, particles, tension));
    }

    /** As above, and with a {@link Plastic3} stress on the particles if {@code plastic}. */
    public ParticleSimulation3(GpuContext context, int nx, int ny, int nz, int particles, boolean tension,
                               boolean plastic) {
        this(prepare(context, nx, ny, nz, particles, tension, plastic));
    }

    /**
     * Finishes what {@link #prepare} made, on the owning thread: the buffers cleared, in one submission. The step and the
     * level of detail are each recorded as one on their first run. The preparation is this simulation's from then on.
     */
    public ParticleSimulation3(Prepared prepared) {
        prepared.take();
        accelerator = prepared.accelerator;
        tension = prepared.tension;
        plastic = prepared.plastic;
        sizes = prepared.sizes;
        step = prepared.step;
        runner = prepared.runner;
        lod = prepared.lod;
        runner.clear();
    }

    public int nx() {
        return step.nx;
    }

    public int ny() {
        return step.ny;
    }

    public int nz() {
        return step.nz;
    }

    public int particles() {
        return step.particles;
    }

    /** Whether this step has surface tension's passes, which its parameters then set the strength of. */
    public boolean tension() {
        return tension;
    }

    /** Whether the particles carry a {@link Plastic3} stress, and a kind that picks their material from a table. */
    public boolean plastic() {
        return plastic;
    }

    /** Whether a step is one GPU submission, as opposed to the CPU fallback. */
    public boolean onGpu() {
        return runner.onDevice();
    }

    /**
     * Replaces the particles, in node units and node units per second, and the parameters ({@code Flip3.params}); every
     * particle starts at its rest volume, with no affine velocity and, if it carries one, no stress.
     */
    public void load(float[][] at, float[][] velocity, float[] mass, int[] params) {
        load(at, velocity, mass, null, params);
    }

    /**
     * As above, and each particle's {@link Plastic3#KIND}, which picks its row of the {@linkplain #materials table}; null is
     * every particle of kind 0. A simulation that is not plastic has no kinds and takes none.
     */
    public void load(float[][] at, float[][] velocity, float[] mass, float[] kind, int[] params) {
        if (plastic) {
            write(Plastic3.KIND, kind != null ? kind : new float[mass.length]);
        } else if (kind != null) {
            throw new IllegalArgumentException("a simulation that is not plastic has no kinds of particle");
        }
        write("x", at[0]);
        write("y", at[1]);
        write("z", at[2]);
        write("u", velocity[0]);
        write("v", velocity[1]);
        write("w", velocity[2]);
        write("m", mass);
        if (sizes) {
            for (String field : Sizes.PARCEL) {
                write(field, new float[mass.length]);
            }
        }
        nominalMass = Float.MAX_VALUE;
        for (float m : mass) {
            if (m > 0) {
                nominalMass = Math.min(nominalMass, m);
            }
        }
        float[] rest = new float[mass.length];
        java.util.Arrays.fill(rest, 1f);
        write("j", rest);
        for (String affine : List.of("c00", "c01", "c02", "c10", "c11", "c12", "c20", "c21", "c22")) {
            write(affine, new float[mass.length]);
        }
        if (plastic) {
            for (String stress : Plastic3.STRESS_NAMES) {
                write(stress, new float[mass.length]);
            }
        }
        runner.write("params", params);
        float[] full = new float[runner.program().buffers().get("level").length()];
        java.util.Arrays.fill(full, Flip3.GROUP);
        write("level", full);
        float[] ones = new float[mass.length];
        java.util.Arrays.fill(ones, 1f);
        write("stay", ones);
        write("target", full);
        write("view", new float[] {0, 0, 0, 1e9f, 1});
        steps = 0;
    }

    /**
     * The parameters of the particles' sizes ({@link Sizes#params}), from the next call of them on.
     *
     * @throws IllegalStateException if the simulation was made without them
     */
    public void sizes(int[] params) {
        if (!sizes) {
            throw new IllegalStateException("this simulation was made without particles of varying size");
        }
        runner.write("sizeParams", params);
    }

    /** Replaces the parameters without touching the particles. */
    public void params(int[] params) {
        runner.write("params", params);
    }

    /** Replaces the table of materials ({@link Plastic3#table}) a plastic simulation's particles read by their kind. */
    public void materials(int[] table) {
        if (!plastic) {
            throw new IllegalStateException("a simulation that is not plastic has no materials");
        }
        runner.write(Plastic3.TABLE, table);
    }

    /** Takes {@code count} steps. */
    public void advance(int count) {
        for (int k = 0; k < count; k++) {
            runner.run(step.step());
            steps++;
            if (!step.sort().isEmpty() && ++sinceSort >= SORT_EVERY) {
                runner.run(step.sort());
                sinceSort = 0;
            }
            if (sizes && ++sinceSizes >= SIZES_EVERY) {
                runner.run(step.sizes());
                sinceSizes = 0;
            }
        }
        stepsInFlight |= count > 0;
    }

    /**
     * The grid as the last step's scatter left it, {@code {m, mu, mv, mw}} per node, index {@code (k·ny + j)·nx + i}.
     * A readback: this waits for every step dispatched so far.
     */
    public float[][] grid() {
        return new float[][] {read("gm"), read("gmu"), read("gmv"), read("gmw")};
    }

    /**
     * The {@code J} of the particles that hold a real share of the water, which is every particle until some are thinned out.
     * A slot that is fading out has little mass and is carried along as a tracer, so its {@code J} can wander to anything without
     * the water being any more compressed; those are left out, at under half the mass a particle was loaded with. A readback,
     * like {@link #grid}.
     */
    public float[] compression() {
        float[] volume = read("j");
        float[] mass = read("m");
        // With particles of varying size, a small one is as real a share of the water as a large one.
        float floor = sizes ? Float.MIN_VALUE : 0.5f * nominalMass;
        int kept = 0;
        for (float m : mass) {
            if (m >= floor) {
                kept++;
            }
        }
        if (kept == mass.length) {
            return volume;
        }
        float[] out = new float[kept];
        int k = 0;
        for (int p = 0; p < mass.length; p++) {
            if (mass[p] >= floor) {
                out[k++] = volume[p];
            }
        }
        return out;
    }

    /**
     * One of the particles' fields ({@code x}, {@code m}, {@code c01}, any of {@link Flip3Step}'s), every slot's. A
     * readback, like {@link #grid}.
     */
    public float[] particles(String field) {
        return read(field);
    }

    /** {@code {u, v, w}} of every particle. A readback, like {@link #grid}. */
    public float[][] velocities() {
        return new float[][] {read("u"), read("v"), read("w")};
    }

    /**
     * Moves every group of slots one factor of two toward the level its distance from the eye asks for: all of them within
     * {@code near} node spacings of {@code eye} (in nodes), half as many at each doubling of the distance, and never fewer

     * the whole way from eight slots to one. A {@code near} of 1e9 asks for all of them.
     */
    public void refine(float[] eye, float near, int floor) {
        if (!step.sort().isEmpty()) {
            throw new IllegalStateException("a sorted simulation moves its particles between slots; it has no level of "
                    + "detail, which is kept by slot");
        }
        write("view", new float[] {eye[0], eye[1], eye[2], near, floor});
        runner.run(lod);
    }

    /** How many slots are active: those with mass, which includes any still giving theirs away. A readback. */
    public int active() {
        int active = 0;
        for (float mass : read("m")) {
            if (mass > 0) {
                active++;
            }
        }
        return active;
    }

    /** Steps taken since the last {@link #load}. */
    public long steps() {
        return steps;
    }

    /**
     * The {@code VkBuffer} behind one of the step's buffers ({@code gm}, {@code gmu}, {@code gmv}, {@code gmw}
     * for the grid; {@code x}, {@code y}, {@code z} for the particles), so a picture on the same device can read
     * it without a copy. It holds 32-bit floats, and the grid's index is {@code (k·ny + j)·nx + i}.
     *
     * <p>Valid until {@link #close()}. Call {@link #finish()} before a draw reads it.
     *
     * @throws IllegalArgumentException if there is no such buffer
     * @throws IllegalStateException    if the simulation is on the CPU, where there is no {@code VkBuffer}
     */
    public long vkBuffer(String name) {
        if (!runner.program().buffers().containsKey(name)) {
            throw new IllegalArgumentException("no buffer named '" + name + "'; it has "
                    + runner.program().buffers().keySet());
        }
        return runner.resident(name).vkBuffer();
    }

    /**
     * A keeper of this simulation's steps in {@code feed}, beside it on the device it computes on: copies of the grid's
     * mass, {@code gm}, which {@link SurfaceTechnique} marches. Made, kept into and closed on the thread that steps, and
     * closed before this is.
     *
     * @throws IllegalStateException if the simulation is on the CPU, which has no device to keep them on
     */
    public FeedKeeper keeper(Feed feed) {
        if (!onGpu()) {
            throw new IllegalStateException("a simulation on the CPU has no device to keep its steps beside");
        }
        return FeedKeeper.beside(accelerator, runner.resident("gm"), feed);
    }

    /**
     * The light this simulation's surface gathers on the floor under it ({@link Caustics}), worked out beside it on the
     * device it computes on, and kept with its grid: a keeper from {@link Caustics#keeper} in place of {@link #keeper}.
     * Made, run and closed on the thread that steps, and closed before this is.
     *
     * @param restMass the mass of a node of rest fluid, the surface being where the grid crosses half of it
     * @param map      texels along a side of the floor's map
     * @param photons  photons along a side of the lattice traced
     * @throws IllegalStateException if the simulation is on the CPU
     */
    public Caustics caustics(double restMass, int map, int photons) {
        if (!onGpu()) {
            throw new IllegalStateException("a simulation on the CPU has no device to trace its light beside");
        }
        return new Caustics(accelerator, runner.resident("gm"), nx(), ny(), nz(), restMass, map, photons);
    }

    /**
     * As above, and the bubbles kept after the light: as many as {@code bubbles}, made from the water where it strikes
     * itself, carried by it, floating and gathering on its surface ({@link Bubbles}), each time the light is worked
     * out. None for zero; else a power of two.
     */
    public Caustics caustics(double restMass, int map, int photons, int bubbles) {
        if (bubbles <= 0) {
            return caustics(restMass, map, photons);
        }
        if (!onGpu()) {
            throw new IllegalStateException("a simulation on the CPU has no device to trace its light beside");
        }
        Bubbles.Source source = new Bubbles.Source(runner.resident("x"), runner.resident("y"), runner.resident("z"),
                runner.resident("u"), runner.resident("v"), runner.resident("w"), runner.resident("m"),
                runner.resident("gu"), runner.resident("gv"), runner.resident("gw"), particles(), bubbles);
        return new Caustics(accelerator, runner.resident("gm"), nx(), ny(), nz(), restMass, map, photons, source);
    }

    /**
     * As above, and the water thrown clear, as many parcels as {@code spray} at most, gathered after the bubbles
     * ({@link Spray}) each time the light is worked out, for {@link SprayTechnique} to draw. None for zero.
     *
     * @throws IllegalStateException if there is spray to keep and the simulation was made without particles of
     *                               varying size, which are what throws it
     */
    public Caustics caustics(double restMass, int map, int photons, int bubbles, int spray) {
        if (spray <= 0) {
            return caustics(restMass, map, photons, bubbles);
        }
        if (!sizes) {
            throw new IllegalStateException("only a simulation with particles of varying size throws water clear");
        }
        if (bubbles <= 0 || !onGpu()) {
            throw new IllegalStateException("spray is kept after the bubbles, on the GPU");
        }
        Bubbles.Source source = new Bubbles.Source(runner.resident("x"), runner.resident("y"), runner.resident("z"),
                runner.resident("u"), runner.resident("v"), runner.resident("w"), runner.resident("m"),
                runner.resident("gu"), runner.resident("gv"), runner.resident("gw"), particles(), bubbles);
        Spray.Source thrown = new Spray.Source(runner.resident("x"), runner.resident("y"), runner.resident("z"),
                runner.resident("pm"), runner.resident("drop"), runner.resident("spread"), particles(), spray);
        return new Caustics(accelerator, runner.resident("gm"), nx(), ny(), nz(), restMass, map, photons, source,
                thrown);
    }

    /** One of the particles' fields written as {@code values} has it, every slot's: for tests, which set up a moment. */
    void poke(String field, float[] values) {
        write(field, values);
    }

    /** Blocks until every step taken so far has finished: the dependency between the kernels and a draw. */
    public void finish() {
        runner.finish();
        stepsInFlight = false;
    }

    @Override
    public void close() {
        runner.close();
        accelerator.close();
    }

    /**
     * Where the solid is and how it moves, from the next step on, until it is told again (the boundary contract,
     * sim-core's {@link Solid}). The fluid holds it there for the steps it runs, moving at the velocity it gives.
     *
     * @param cell the node spacing, in metres
     * @throws IllegalStateException if the simulation was made without a solid ({@link #prepareWithSolid})
     */
    public void solid(Solid solid, double cell) {
        requireSolid();
        // Written in place, where the steps read it: so no step still running may be reading the last one. After
        // load, which waits for them, as a coupled interval has it, there is nothing to wait for.
        if (stepsInFlight) {
            runner.finish();
            stepsInFlight = false;
        }
        runner.resident("solid").poke(Flip3.solid(solid, cell));
    }

    /**
     * What the fluid did to {@code solid} over the steps since the last call, which ran {@code seconds}: the force and
     * the torque about its centre (sim-core's {@link Load}), from the impulse each node gave it. The impulses are summed
     * on the device into six numbers, and set to zero there for the next interval ({@link Flip3#loadParts}); this waits
     * for that one submission, and reads the six where they are.
     *
     * @param solid   the solid as the fluid was told it, for these steps; its centre is the device's already
     * @param cell    the node spacing, in metres
     * @param density the water's density at rest, in kilograms a cubic metre
     * @param rho0    its rest density in the simulation's own units, as its parameters have it
     */
    public Load load(Solid solid, double cell, double density, double rho0, double seconds) {
        requireSolid();
        runner.run(step.solidLoad()).await();
        stepsInFlight = false;
        int[] words = runner.peek("load");
        float[] sums = new float[words.length];
        for (int k = 0; k < words.length; k++) {
            sums[k] = Float.intBitsToFloat(words[k]);
        }
        return Flip3.solidLoad(sums, cell, density, rho0, seconds);
    }

    /**
     * {@link #load}'s sum, submitted and not waited for: the impulses the nodes gave the solid since the last sum, added
     * into the six words of {@code load} on the device, and set to zero there. For a coupling that hands them on to the
     * body by a kernel of its own, after this on the same queue, rather than through the host ({@link #summedLoad} reads
     * them once that has been waited for).
     */
    public void sumLoad() {
        requireSolid();
        runner.run(step.solidLoad());
        stepsInFlight = true;
    }

    /**
     * {@link #sumLoad}'s passes appended to {@code sequence}, another's, on {@code accelerator} of the same context: so a
     * coupling records the sum, its own kernels and a body's step as one submission ({@link Recording}).
     */
    public void recordSumLoad(Accelerator accelerator, DispatchSequence.Builder sequence) {
        requireSolid();
        Recording.append(accelerator, sequence, step.solidLoad(), runner::resident, Scatter.WORKGROUP,
                Scatter.SUBGROUP);
    }

    /** The resident buffer behind one of the step's buffers, such as {@code solid} or {@code load}. */
    public ResidentBuffer resident(String name) {
        if (!runner.program().buffers().containsKey(name)) {
            throw new IllegalArgumentException("no buffer named '" + name + "'; it has "
                    + runner.program().buffers().keySet());
        }
        return runner.resident(name);
    }

    /**
     * What the last {@link #sumLoad} summed, as {@link #load} gives it, read where it is: right once that sum has been
     * waited for ({@link #finish}).
     */
    public Load summedLoad(double cell, double density, double rho0, double seconds) {
        requireSolid();
        int[] words = runner.peek("load");
        float[] sums = new float[words.length];
        for (int k = 0; k < words.length; k++) {
            sums[k] = Float.intBitsToFloat(words[k]);
        }
        return Flip3.solidLoad(sums, cell, density, rho0, seconds);
    }

    private void requireSolid() {
        if (!step.buffers().containsKey("solid")) {
            throw new IllegalStateException("this simulation was made without a solid; make it with prepareWithSolid");
        }
    }

    private void write(String buffer, float[] values) {
        runner.write(buffer, values);
    }

    private float[] read(String buffer) {
        return runner.floats(buffer);
    }
}
