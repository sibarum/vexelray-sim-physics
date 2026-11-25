package dev.vexelray.sim.fluid.particle;

import dev.supirvast.vastir.build.Body;
import dev.supirvast.vastir.pass.BufferSpec;
import dev.supirvast.vastir.pass.Buffered;
import dev.supirvast.vastir.pass.CountingSort;
import dev.supirvast.vastir.pass.Pass;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * A whole {@link Flip3} step as data, as {@link FlipStep} is for two dimensions: which kernel, over which named buffers,
 * with how many invocations, in order. Nothing here runs anything.
 *
 * <p>Particles carry {@code x, y, z, u, v, w, m, j} and the affine velocity {@code c00 … c22}, row by row; start
 * {@code j} at 1 and {@code C} at zero. The scatter is direct, so the particles' order costs speed and not
 * correctness; a step made {@code sorted} has the passes that put them back in order ({@link #sort}).
 */
public final class Flip3Step implements Buffered {

    public final int nx;
    public final int ny;
    public final int nz;
    public final int particles;

    private final Map<String, BufferSpec> buffers = new LinkedHashMap<>();
    private final List<Pass> step;
    private final List<Pass> lod;
    private final List<Pass> lodTarget;
    private final List<Pass> solidLoad;
    private final List<Pass> sort;
    private final List<Pass> sizes;

    /** A step over an {@code nx × ny × nz} grid of nodes and a fixed number of particles, without surface tension. */
    public Flip3Step(int nx, int ny, int nz, int particles) {
        this(nx, ny, nz, particles, false);
    }

    /**
     * As above, and with {@code tension}, the passes of {@link Tension3} between the scatter and the grid: the mass
     * to a colour, blurred, its capillary stress, and the grid with that stress's force. Its strength is {@code σ} in
     * the parameters.
     */
    public Flip3Step(int nx, int ny, int nz, int particles, boolean tension) {
        this(nx, ny, nz, particles, tension, false);
    }

    /**
     * As above, and with {@code plastic}, a {@link Plastic3} stress on every particle, {@code sxx … syz}, which start at zero:
     * the scatter adds its impulse and the advect takes it on. Each particle's {@code kind} picks its material from the
     * {@code materials} table ({@link Plastic3#table}); both start at zero, which is every particle of kind 0 and every
     * kind water.
     */
    public Flip3Step(int nx, int ny, int nz, int particles, boolean tension, boolean plastic) {
        this(nx, ny, nz, particles, tension, plastic, false);
    }

    /**
     * As above, and with {@code solid}, a solid in the fluid ({@link Flip3#gridWithSolid}): its {@code solid} buffer,
     * {@link Flip3#SOLID_WORDS} words, and the impulse the fluid gives it at each node, {@code gix, giy, giz}, which
     * accumulate until they are set to zero. All start undefined, so the caller writes them first.
     */
    public Flip3Step(int nx, int ny, int nz, int particles, boolean tension, boolean plastic, boolean solid) {
        this(nx, ny, nz, particles, tension, plastic, solid, false);
    }

    /**
     * As above, and with {@code sorted}, the passes of a sort of the particles by cell ({@link #sort}), which keeps a
     * step fast as the fluid stirs its particles out of order. A sort moves every particle to another slot, so it is
     * not for a step whose level of detail ({@link #lod}) is used: that keeps state by slot.
     */
    public Flip3Step(int nx, int ny, int nz, int particles, boolean tension, boolean plastic, boolean solid,
                     boolean sorted) {
        this(nx, ny, nz, particles, tension, plastic, solid, sorted, false);
    }

    /**
     * As above, and with {@code sizes}, the passes of {@link Sizes}: particles that split where the water is stirred and
     * come back together where it is calm ({@link #sizes}). Their parameters are {@code sizeParams}
     * ({@link Sizes#params}), which the caller writes. Not with {@code plastic}, nor with the level of detail; see
     * {@link Sizes}.
     */
    public Flip3Step(int nx, int ny, int nz, int particles, boolean tension, boolean plastic, boolean solid,
                     boolean sorted, boolean sizes) {
        if (sizes && plastic) {
            throw new IllegalArgumentException("particles of varying size are not for a plastic step");
        }
        if (particles < 1) {
            throw new IllegalArgumentException("a step needs particles, got " + particles);
        }
        this.nx = nx;
        this.ny = ny;
        this.nz = nz;
        this.particles = particles;
        int nodes = nx * ny * nz;
        for (String field : Flip3.PARTICLE) {
            buffers.put(field, new BufferSpec(field, Body.F32, particles));
        }
        for (String field : List.of("gm", "gmu", "gmv", "gmw", "gu", "gv", "gw")) {
            buffers.put(field, new BufferSpec(field, Body.F32, nodes));
        }
        buffers.put("params", new BufferSpec("params", Body.F32, Flip3.PARAM_COUNT));
        int groups = Math.max(1, particles / Flip3.GROUP);
        buffers.put("level", new BufferSpec("level", Body.F32, groups));
        buffers.put("target", new BufferSpec("target", Body.F32, groups));
        buffers.put("stay", new BufferSpec("stay", Body.F32, particles));
        buffers.put("view", new BufferSpec("view", Body.F32, Flip3.VIEW_COUNT));
        if (plastic) {
            for (String field : Plastic3.STRESS_NAMES) {
                buffers.put(field, new BufferSpec(field, Body.F32, particles));
            }
            buffers.put(Plastic3.KIND, new BufferSpec(Plastic3.KIND, Body.F32, particles));
            buffers.put(Plastic3.TABLE, new BufferSpec(Plastic3.TABLE, Body.F32, Plastic3.SLOTS * Plastic3.WORDS));
        }
        List<Pass> passes = new ArrayList<>();
        passes.add(new Pass("clear", Flip3.clear(nx, ny, nz), Flip3.CLEAR_BUFFERS, List.of(Flip3.CLEAR_NAMES), nodes));
        passes.add(plastic
                ? new Pass("scatter", Flip3.plasticScatter(nx, ny, nz), Flip3.PLASTIC_SCATTER_BUFFERS,
                        List.of(Flip3.PLASTIC_SCATTER_NAMES), particles)
                : new Pass("scatter", Flip3.scatter(nx, ny, nz), Flip3.SCATTER_BUFFERS, List.of(Flip3.SCATTER_NAMES),
                        particles));
        if (tension) {
            for (String field : List.of("c0", "c1")) {
                buffers.put(field, new BufferSpec(field, Body.F32, nodes));
            }
            for (String field : Tension3.STRESS_NAMES) {
                buffers.put(field, new BufferSpec(field, Body.F32, nodes));
            }
            // The mass to a colour, then blurred; the two colour buffers take turns, and the last one written is read.
            String from = "gm";
            for (int k = 0; k < Flip.TENSION_BLURS; k++) {
                String to = k % 2 == 0 ? "c0" : "c1";
                passes.add(new Pass("blur" + k, Tension3.blur(nx, ny, nz, k == 0), Tension3.BLUR_BUFFERS,
                        List.of(from, to, "params"), nodes));
                from = to;
            }
            List<String> stress = new ArrayList<>(List.of(from));
            stress.addAll(List.of(Tension3.STRESS_NAMES));
            passes.add(new Pass("stress", Tension3.stress(nx, ny, nz), Tension3.STRESS_BUFFERS, stress, nodes));
            List<String> grid = new ArrayList<>(List.of(Flip3.GRID_NAMES));
            grid.addAll(List.of(Tension3.STRESS_NAMES));
            grid.add(from);
            if (solid) {
                grid.addAll(List.of(Flip3.SOLID_NAMES));
                passes.add(new Pass("grid", Flip3.gridWithSolid(nx, ny, nz, true), Flip3.TENSION_SOLID_GRID_BUFFERS,
                        grid, nodes));
            } else {
                passes.add(new Pass("grid", Flip3.gridWithTension(nx, ny, nz), Flip3.TENSION_GRID_BUFFERS, grid,
                        nodes));
            }
        } else if (solid) {
            passes.add(new Pass("grid", Flip3.gridWithSolid(nx, ny, nz, false), Flip3.SOLID_GRID_BUFFERS,
                    List.of(Flip3.SOLID_GRID_NAMES), nodes));
        } else {
            passes.add(new Pass("grid", Flip3.grid(nx, ny, nz), Flip3.GRID_BUFFERS, List.of(Flip3.GRID_NAMES), nodes));
        }
        if (solid) {
            // Mapped, so the host writes where the solid is in place each interval, with no submission of its own.
            buffers.put("solid", new BufferSpec("solid", Body.F32, Flip3.SOLID_WORDS, true));
            for (String field : List.of("gix", "giy", "giz")) {
                buffers.put(field, new BufferSpec(field, Body.F32, nodes));
            }
            buffers.put("loadParts", new BufferSpec("loadParts", Body.F32, Flip3.LOAD_PARTS * Flip3.LOAD_WORDS));
            // Mapped, so the host reads the six sums where they are, with no submission of its own.
            buffers.put("load", new BufferSpec("load", Body.F32, Flip3.LOAD_WORDS, true));
            solidLoad = List.of(
                    new Pass("loadParts", Flip3.loadParts(nx, ny, nz), Flip3.LOAD_PARTS_BUFFERS,
                            List.of(Flip3.LOAD_PARTS_NAMES), Flip3.LOAD_PARTS),
                    new Pass("loadSum", Flip3.loadSum(), Flip3.LOAD_SUM_BUFFERS, List.of(Flip3.LOAD_SUM_NAMES), 1));
        } else {
            solidLoad = List.of();
        }
        passes.add(plastic
                ? new Pass("advect", Flip3.plasticAdvect(nx, ny, nz), Flip3.PLASTIC_ADVECT_BUFFERS,
                        List.of(Flip3.PLASTIC_ADVECT_NAMES), particles)
                : new Pass("advect", Flip3.advect(nx, ny, nz), Flip3.ADVECT_BUFFERS, List.of(Flip3.ADVECT_NAMES),
                        particles));
        step = List.copyOf(passes);
        if (sizes) {
            Sizes.buffers(buffers, nodes, particles);
            this.sizes = Sizes.passes(nx, ny, nz, particles, solid);
        } else {
            this.sizes = List.of();
        }
        if (sorted) {
            List<String> particle = new ArrayList<>(List.of(Flip3.PARTICLE));
            particle.add("stay");
            if (plastic) {
                particle.addAll(List.of(Plastic3.STRESS_NAMES));
                particle.add(Plastic3.KIND);
            }
            if (sizes) {
                // A parcel is kept in its slot's fields as the water is, and moves with it.
                particle.addAll(List.of(Sizes.PARCEL));
            }
            List<String> moved = particle.stream().map(field -> "s" + field).toList();
            for (String field : moved) {
                buffers.put(field, new BufferSpec(field, Body.F32, particles));
            }
            int length = CountingSort.length(Flip3.sortCells(nx, ny, nz));
            buffers.put("keys", new BufferSpec("keys", Body.I32, particles));
            buffers.put("ranks", new BufferSpec("ranks", Body.I32, particles));
            buffers.put("counts", new BufferSpec("counts", Body.I32, length));
            buffers.put("starts", new BufferSpec("starts", Body.I32, length));
            buffers.put("sums", new BufferSpec("sums", Body.I32, CountingSort.blocks(length)));
            List<Pass> sorting = new ArrayList<>();
            sorting.add(new Pass("sortCount", Flip3.sortCount(nx, ny, nz), Flip3.SORT_COUNT_BUFFERS,
                    List.of("x", "y", "z", "counts", "keys", "ranks"), particles));
            sorting.addAll(CountingSort.scan(length, "counts", "starts", "sums"));
            List<String> permute = new ArrayList<>(List.of("keys", "ranks", "starts"));
            permute.addAll(particle);
            permute.addAll(moved);
            sorting.add(new Pass("sortPermute", CountingSort.permute(particle.size()),
                    CountingSort.permuteBuffers(particle.size()), permute, particles));
            List<String> copy = new ArrayList<>(moved);
            copy.addAll(particle);
            sorting.add(new Pass("sortCopy", Flip3.copy(particle.size()), Flip3.copyBuffers(particle.size()), copy,
                    particles));
            sort = List.copyOf(sorting);
        } else {
            sort = List.of();
        }
        lodTarget = List.of(new Pass("lodTarget", Flip3.lodTarget(particles / Flip3.GROUP), Flip3.TARGET_BUFFERS,
                List.of(Flip3.TARGET_NAMES), Math.max(1, particles / Flip3.GROUP)));
        lod = List.of(new Pass("lod", Flip3.lod(nx, ny, nz, particles / Flip3.GROUP), Flip3.LOD_BUFFERS,
                List.of(Flip3.LOD_NAMES), Math.max(1, particles / Flip3.GROUP)));
    }

    @Override
    public Map<String, BufferSpec> buffers() {
        return buffers;
    }

    /**
     * Moves every group of {@link Flip3#GROUP} slots a little toward its {@code target} active slots: mass moves from the slots that
     * are leaving to the ones that stay, a share of what is left each call, so a group needs a hundred calls or so to get there. The
     * {@code stay} flag of each slot says which are meant to be active, and starts at one. {@code level} and {@code target} start at the group size, and a
     * simulation that never sets a target never changes it.
     */
    public List<Pass> lod() {
        return lod;
    }

    /** Sets each group's {@code target} from its distance to the eye in {@code view}; see {@link Flip3#lodTarget}. */
    public List<Pass> lodTarget() {
        return lodTarget;
    }

    /**
     * With {@code sorted}, the particles sorted by the cell they are in, and copied back over themselves: count, scan,
     * permute, copy. Run it between steps; the counts must be zero before it, which the sort itself leaves them, so
     * zero them once when the buffers are made. Without, none.
     */
    public List<Pass> sort() {
        return sort;
    }

    /**
     * With {@code sizes}, a call of {@link Sizes}: the stirred split into free slots, then calm particles that touch even
     * out and merge. Run it between steps; without, none.
     */
    public List<Pass> sizes() {
        return sizes;
    }

    /** One step: clear, scatter, the tension's passes if it has them, grid, advect. */
    public List<Pass> step() {
        return step;
    }

    /**
     * With a solid, the passes that sum what the fluid did to it since they last ran, into the six words of {@code load},
     * and set the impulses to zero ({@link Flip3#loadParts}, {@link Flip3#loadSum}); without one, none.
     */
    public List<Pass> solidLoad() {
        return solidLoad;
    }
}
