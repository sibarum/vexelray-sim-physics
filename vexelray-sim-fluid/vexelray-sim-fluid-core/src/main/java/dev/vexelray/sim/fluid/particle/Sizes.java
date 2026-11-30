package dev.vexelray.sim.fluid.particle;

import dev.supirvast.vastir.build.Body;
import dev.supirvast.vastir.core.AtomicOp;
import dev.supirvast.vastir.core.BinaryOp;
import dev.supirvast.vastir.core.Buffer;
import dev.supirvast.vastir.core.Expr;
import dev.supirvast.vastir.core.Function;
import dev.supirvast.vastir.core.LocalVar;
import dev.supirvast.vastir.pass.BufferSpec;
import dev.supirvast.vastir.pass.Pass;
import dev.supirvast.vastir.type.Type;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Set;

import static dev.supirvast.vastir.build.Body.F32;
import static dev.supirvast.vastir.build.Body.I32;
import static dev.supirvast.vastir.build.Body.abs;
import static dev.supirvast.vastir.build.Body.add;
import static dev.supirvast.vastir.build.Body.and;
import static dev.supirvast.vastir.build.Body.clamp;
import static dev.supirvast.vastir.build.Body.div;
import static dev.supirvast.vastir.build.Body.eq;
import static dev.supirvast.vastir.build.Body.f;
import static dev.supirvast.vastir.build.Body.gt;
import static dev.supirvast.vastir.build.Body.i;
import static dev.supirvast.vastir.build.Body.load;
import static dev.supirvast.vastir.build.Body.lt;
import static dev.supirvast.vastir.build.Body.max;
import static dev.supirvast.vastir.build.Body.mod;
import static dev.supirvast.vastir.build.Body.mul;
import static dev.supirvast.vastir.build.Body.not;
import static dev.supirvast.vastir.build.Body.or;
import static dev.supirvast.vastir.build.Body.sqrt;
import static dev.supirvast.vastir.build.Body.sub;
import static dev.supirvast.vastir.build.Body.toFloat;
import static dev.supirvast.vastir.build.Body.toInt;
import static dev.supirvast.vastir.build.Body.v;

/**
 * Particles of varying size for {@link Flip3}: water splits where it is stirred and comes back together where it is
 * calm, and every particle's mass, momentum, centre of mass and {@code Σ m·J} are what they were through both.
 *
 * <h2>Sizes</h2>
 *
 * <p>A particle's size is its mass. The largest is the mass it was seeded with ({@link #params}' {@code largest}); a
 * particle is a ball of water of its own volume, {@code m/ρ₀} node volumes, so its radius is {@code ∛(3m/4πρ₀)} nodes.
 * A slot with no mass is empty, which the step already skips, and is free for a split to take.
 *
 * <h2>Stirred and calm</h2>
 *
 * <p>How stirred a particle is, is how fast the water around it is being deformed: the size of the symmetric part of its
 * affine velocity {@code C}, {@code |D| = |(C + Cᵀ)/2|}, in a second's inverse. Turning alone does not count. Over
 * {@code split} a particle splits; under {@code calm} it may join its neighbours; between, nothing happens to it.
 *
 * <h2>A split</h2>
 *
 * <p>A stirred particle that is at least twice the smallest takes a free slot and gives it half its mass. The two halves
 * are put either side of where it was, half a half's radius each way along a direction its slot and the child's pick,
 * with the velocity the particle's own {@code C} gives there ({@code v ± C·h}), the same {@code C} and the same
 * {@code J}. Their centre, their momentum and {@code Σ m·J} are the particle's. With no free slot, nothing splits.
 *
 * <h2>Coming back together</h2>
 *
 * <p>Calm particles that are not whole (of the largest size) and touch others (their centres closer than their radii
 * summed) pair off, each choosing one: a pair that fits under the largest together, the lightest such and then the
 * nearest; else the lightest pair with one that is not whole either. A whole particle has nothing to do, so does not
 * look, and is not chosen: the ones that look are listed ({@link #claim}), so still water, calm and whole, costs next to
 * nothing. Where two chose each other, the lower slot does it for both:
 *
 * <ul>
 *   <li><b>Merge</b>: together under the largest, they become one in the lower slot, at their centre of mass, its
 *       velocity, {@code C} and {@code J} the mass-weighted average of theirs. The other slot is emptied.</li>
 *   <li><b>Make one whole</b>: else the lighter gives the heavier what it lacks of the largest, carrying its velocity,
 *       {@code C} and {@code J} with it, and the heavier moves toward the lighter by the share of its new mass it took, so
 *       their centre of mass is where it was. The lighter keeps the rest. So every pairing leaves one whole particle, and
 *       what is left over is smaller, to merge or make another whole in its turn. (Evening the two out instead, as at
 *       first, left pairs between half and the largest that never fit together, and spread being part-sized through calm
 *       water, which then all looked for partners at every call: most of what the passes cost after a splash.)</li>
 * </ul>
 *
 * <p>A call runs {@link #ROUNDS} rounds of choosing and pairing, since not every choice is returned. The {@code share}
 * of {@link #params} is no longer read.
 *
 * <h2>Parcels</h2>
 *
 * <p>Water thrown clear is no longer the grid's to move: a slot of it becomes a <b>parcel</b>, one slot standing for
 * many drops of one radius ({@link #PARCEL}: its mass {@code pm}, its drops' radius, its spread). Its {@code m} is zero,
 * so the step's scatter and gather skip it as they skip an empty slot, and it neither pushes on the water nor merges.
 * Each call ({@link #fly}) it flies for the steps since the last: gravity and the drag of air on drops of its radius, so
 * fine drops slow and coarse ones carry on. It lands as water where the grid's mass reaches {@code land} of rest, at a
 * wall, or against the solid; and when its spread grows past {@code widest} it splits in two, as water does. Water is
 * thrown clear where the grid's mass around it is under {@code thin} of rest, or, already broken to the smallest, under
 * {@code fine}: where the surface is not drawn. Never within {@link #WALL_MARGIN} of a wall or of the solid, where the
 * grid holds less.
 *
 * <p>Not for a step with {@link Plastic3} stress or a level of detail: a split copies {@link Flip3#PARTICLE}'s fields
 * only, and moves mass between slots the level of detail does not know about.
 */
public final class Sizes {

    /**
     * {@code [largest, smallest, split, calm, share, rho0]}, see {@link #params}; then the parcels'
     * {@code [cell, every, thin, land, spread, widest]}, see {@link #withParcels}.
     */
    public static final int PARAM_COUNT = 13;

    static final int LARGEST = 0;
    static final int SMALLEST = 1;
    static final int SPLIT = 2;
    static final int CALM = 3;
    static final int SHARE = 4;
    static final int RHO0 = 5;
    static final int CELL = 6;
    static final int EVERY = 7;
    static final int THIN = 8;
    static final int LAND = 9;
    static final int SPREAD = 10;
    static final int WIDEST = 11;
    static final int FINE = 12;

    /** Nodes inside the walls' own margin within which water is never thrown clear. */
    static final float WALL_MARGIN = 1.5f;

    /** A parcel's fields: its mass (a slot's {@code m} is then zero), its drops' radius in metres, and its spread in nodes. */
    public static final String[] PARCEL = {"pm", "drop", "spread"};

    /** Air, for the drag on a parcel's drops: its density in kilograms a cubic metre, its viscosity in pascal seconds. */
    static final double AIR_DENSITY = 1.2;
    static final double AIR_VISCOSITY = 1.8e-5;
    /** A sphere's drag coefficient in Newton's regime, which Schiller and Naumann's law is held to at least. */
    static final double DRAG = 0.44;
    /** Substeps a parcel's flight is taken in, a call. */
    static final int FLIGHT_STEPS = 4;

    /** How far apart, in nodes, two particles that do not touch may still pair: as far as the cells looked in reach. */
    static final float NEAR = 1;

    /** Rounds of choosing and pairing a call. */
    public static final int ROUNDS = 4;

    /**
     * The counts a call keeps ({@code sizeCounts}): the free slots, the slots claimed, the particles listed to look for a
     * partner, then the pairs each round made.
     */
    static final int COUNTS = 3 + ROUNDS;

    /** The cells a candidate looks in: its own and the 26 around it. */
    static final int CELLS = 27;

    /**
     * How many candidates look for partners in a round at most; the rest wait for the next call. Each takes
     * {@link #CELLS} words of each of the two buffers a round's cells are kept in.
     */
    static final int LOOKING = 65536;

    /** How many invocations walk the cells of a round, each taking one candidate-and-cell after another. */
    static final int WORKERS = 65536;

    /** The candidates looking in a round at most, for {@code particles} slots. */
    static int looking(int particles) {
        return Math.min(particles, LOOKING);
    }

    /** Two masses within this share of the largest are the same size, and a pair that sums to within it of the largest fits. */
    static final float SAME = 1e-3f;

    /** The buffers that are integers; the rest are floats. */
    private static final Set<String> INTS = Set.of("sizeHeads", "sizeNext", "sizeFree", "sizeCounts", "sizeChoice",
            "sizeCandidates", "sizeCellBest");

    private Sizes() {
    }

    /**
     * The parameters as {@code sizeParams} words.
     *
     * @param largest  the largest a particle is, in mass: the mass it was seeded with
     * @param smallest the smallest a split leaves, in mass
     * @param split    how stirred a particle splits at, {@code |D|} in a second's inverse
     * @param calm     how calm it must be to join another, likewise; below {@code split}
     * @param share    in {@code (0, 1]}; no longer read, since a pair too big to merge makes one whole (the class says)
     * @param rho0     the rest density, in mass per node, as the step's
     */
    public static int[] params(double largest, double smallest, double split, double calm, double share, double rho0) {
        if (!(largest > 0) || !(smallest > 0 && smallest <= largest) || !(calm >= 0 && calm < split)
                || !(share > 0 && share <= 1) || !(rho0 > 0)) {
            throw new IllegalArgumentException("0 < smallest <= largest, 0 <= calm < split, share in (0, 1], rho0 > 0;"
                    + " got largest " + largest + ", smallest " + smallest + ", split " + split + ", calm " + calm
                    + ", share " + share + ", rho0 " + rho0);
        }
        // No parcels: nothing is thin enough to be thrown (thin 0), and nothing to land.
        return new int[] {bits(largest), bits(smallest), bits(split), bits(calm), bits(share), bits(rho0),
                bits(1), bits(1), bits(0), bits(1), bits(0), bits(1e9), bits(0)};
    }

    /** As {@link #withParcels(int[], double, int, double, double, double, double, double)}, with {@code fine} at {@code thin}. */
    public static int[] withParcels(int[] params, double cell, int every, double thin, double land, double spread,
                                    double widest) {
        return withParcels(params, cell, every, thin, thin, land, spread, widest);
    }

    /**
     * {@code params} with parcels: water thrown clear becomes a parcel of drops, as the class says.
     *
     * @param cell   the node spacing, in metres
     * @param every  the fluid's steps between calls, which a parcel flies for each call
     * @param thin   the grid's mass around a particle, as a share of rest, under which it is thrown clear
     * @param fine   the same for water already broken to the smallest: the surface is drawn at half of rest, so
     *               under it such water would not be seen
     * @param land   the share of rest over which a parcel has landed in water; over {@code thin} and {@code fine}
     * @param spread how fast a parcel's drops part, in nodes a node flown
     * @param widest the spread, in nodes, over which a parcel splits in two
     */
    public static int[] withParcels(int[] params, double cell, int every, double thin, double fine, double land,
                                    double spread, double widest) {
        if (!(cell > 0) || every < 1 || !(thin > 0) || !(fine >= thin) || !(land > fine) || !(spread >= 0)
                || !(widest > 0)) {
            throw new IllegalArgumentException("cell > 0, every >= 1, 0 < thin <= fine < land, spread >= 0, widest > 0;"
                    + " got cell " + cell + ", every " + every + ", thin " + thin + ", fine " + fine + ", land " + land
                    + ", spread " + spread + ", widest " + widest);
        }
        int[] out = params.clone();
        out[CELL] = bits(cell);
        out[EVERY] = bits(every);
        out[THIN] = bits(thin);
        out[LAND] = bits(land);
        out[SPREAD] = bits(spread);
        out[WIDEST] = bits(widest);
        out[FINE] = bits(fine);
        return out;
    }

    private static int bits(double value) {
        return Float.floatToRawIntBits((float) value);
    }

    /** The buffers these passes add to a step over {@code nodes} nodes and {@code particles} slots. */
    static void buffers(Map<String, BufferSpec> into, int nodes, int particles) {
        into.put("sizeHeads", new BufferSpec("sizeHeads", I32, nodes));
        into.put("sizeNext", new BufferSpec("sizeNext", I32, particles));
        into.put("sizeFree", new BufferSpec("sizeFree", I32, particles));
        into.put("sizeCounts", new BufferSpec("sizeCounts", I32, COUNTS));
        into.put("sizeCandidates", new BufferSpec("sizeCandidates", I32, particles));
        int looking = looking(particles);
        into.put("sizeCellBest", new BufferSpec("sizeCellBest", I32, looking * CELLS));
        into.put("sizeCellScore", new BufferSpec("sizeCellScore", F32, looking * CELLS));
        into.put("sizeChoice", new BufferSpec("sizeChoice", I32, particles));
        into.put("sizeParams", new BufferSpec("sizeParams", F32, PARAM_COUNT));
        for (String field : PARCEL) {
            into.put(field, new BufferSpec(field, F32, particles));
        }
    }

    /** Every field a slot has: {@link Flip3#PARTICLE}'s, then {@link #PARCEL}'s. */
    static final String[] SLOT = with(Flip3.PARTICLE, PARCEL);

    /**
     * A call: the lists made, the stirred water and the wide parcels split, the parcels flown and the water thrown clear
     * made parcels, then {@link #ROUNDS} rounds of choosing and pairing. With {@code solid}, the parcels land on the
     * step's solid.
     */
    static List<Pass> passes(int nx, int ny, int nz, int particles, boolean solid) {
        int nodes = nx * ny * nz;
        List<Pass> out = new ArrayList<>();
        out.add(pass("sizeClear", clear(nodes), Math.max(nodes, COUNTS), "sizeHeads", "sizeCounts"));
        out.add(pass("sizeList", list(nx, ny, nz), particles,
                "x", "y", "z", "m", "pm", "sizeHeads", "sizeNext", "sizeFree", "sizeCounts", "sizeChoice"));
        out.add(pass("sizeClaim", claim(), particles, with(SLOT, "sizeFree", "sizeCounts", "sizeChoice",
                "sizeParams", "sizeCandidates")));
        out.add(pass("sizeSplit", split(nx, ny, nz), particles, with(SLOT, "sizeChoice", "sizeParams")));
        String[] flying = solid ? with(SLOT, "gm", "params", "sizeParams", "solid") : with(SLOT, "gm", "params",
                "sizeParams");
        out.add(pass("sizeFly", fly(nx, ny, nz, solid), particles, flying));
        int looking = looking(particles);
        int workers = Math.min(looking * CELLS, WORKERS);
        for (int round = 0; round < ROUNDS; round++) {
            out.add(pass("sizeChooseCells" + round, chooseCells(nx, ny, nz, round, looking, workers), workers,
                    with(Flip3.PARTICLE, "sizeHeads", "sizeNext", "sizeParams", "sizeCandidates", "sizeCounts",
                            "sizeCellBest", "sizeCellScore")));
            out.add(pass("sizeChooseBest" + round, chooseBest(round, looking), looking, "sizeChoice",
                    "sizeCandidates", "sizeCounts", "sizeCellBest", "sizeCellScore"));
            out.add(pass("sizePair" + round, pair(round), particles, with(Flip3.PARTICLE, "sizeChoice", "sizeParams",
                    "sizeCounts")));
        }
        return List.copyOf(out);
    }

    private static String[] with(String[] fields, String... more) {
        List<String> all = new ArrayList<>(List.of(fields));
        all.addAll(List.of(more));
        return all.toArray(String[]::new);
    }

    private static Pass pass(String name, Function kernel, int invocations, String... names) {
        return new Pass(name, kernel, bind(names), List.of(names), invocations);
    }

    private static List<Buffer> bind(String... names) {
        List<Buffer> out = new ArrayList<>();
        for (int k = 0; k < names.length; k++) {
            out.add(new Buffer(names[k], k, INTS.contains(names[k]) ? I32 : F32));
        }
        return out;
    }

    /** The buffers a kernel bound with {@code names} sees, by name. */
    private record Bound(List<Buffer> buffers, List<String> names) {
        static Bound of(String... names) {
            return new Bound(bind(names), List.of(names));
        }

        Buffer get(String name) {
            int at = names.indexOf(name);
            if (at < 0) {
                throw new IllegalArgumentException(name + " is not bound");
            }
            return buffers.get(at);
        }
    }

    // --- the kernels --------------------------------------------------------------------------------------------

    /** One invocation a node: its list emptied; the first three also zero the free, claimed and candidate counts. */
    static Function clear(int nodes) {
        Bound bs = Bound.of("sizeHeads", "sizeCounts");
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(lt(v(c), i(nodes)), t -> t.store(bs.get("sizeHeads"), v(c), i(0)));
        b.when(lt(v(c), i(COUNTS)), t -> t.store(bs.get("sizeCounts"), v(c), i(0)));
        return function("sizeClear", b);
    }

    /**
     * One invocation a slot: a particle put at the head of its cell's list (a slot as its index plus one, zero ending
     * a list), an empty slot on the free list; and every slot's choice cleared.
     */
    static Function list(int nx, int ny, int nz) {
        Bound bs = Bound.of("x", "y", "z", "m", "pm", "sizeHeads", "sizeNext", "sizeFree", "sizeCounts", "sizeChoice");
        Body b = new Body();
        LocalVar p = b.let("p", new Expr.InvocationId());
        b.when(lt(v(p), new Expr.InvocationCount()), t -> {
            t.store(bs.get("sizeChoice"), v(p), i(0));
            LocalVar m = t.let("m", load(bs.get("m"), v(p)));
            t.when(gt(v(m), f(0)), u -> {
                LocalVar cell = u.let("cell", cell(load(bs.get("x"), v(p)), load(bs.get("y"), v(p)),
                        load(bs.get("z"), v(p)), nx, ny, nz));
                LocalVar was = u.fetchAtomic("was", AtomicOp.EXCHANGE, bs.get("sizeHeads"), v(cell), add(v(p), i(1)));
                u.store(bs.get("sizeNext"), v(p), v(was));
            });
            // Free: neither water nor a parcel.
            t.when(and(not(gt(v(m), f(0))), not(gt(load(bs.get("pm"), v(p)), f(0)))), u -> {
                LocalVar at = u.fetchAtomic("at", AtomicOp.ADD, bs.get("sizeCounts"), i(0), i(1));
                u.store(bs.get("sizeFree"), v(at), v(p));
            });
        });
        return function("sizeList", b);
    }

    /**
     * One invocation a slot: a stirred particle big enough to halve claims a free slot, written to its choice as the
     * slot plus one. Claimed here and filled by {@link #split}, so no slot is read while it is written. And a calm
     * particle that is not whole is listed in {@code sizeCandidates}, its count the third of {@code sizeCounts}: the
     * particles {@link #chooseCells} looks for a partner for.
     */
    static Function claim() {
        Bound bs = Bound.of(with(SLOT, "sizeFree", "sizeCounts", "sizeChoice", "sizeParams", "sizeCandidates"));
        Buffer params = bs.get("sizeParams");
        Body b = new Body();
        LocalVar p = b.let("p", new Expr.InvocationId());
        b.when(lt(v(p), new Expr.InvocationCount()), t -> {
            LocalVar m = t.let("m", load(bs.get("m"), v(p)));
            LocalVar pm = t.let("pm", load(bs.get("pm"), v(p)));
            LocalVar twice = t.let("twice", mul(f(2 * (1 - SAME)), load(params, i(SMALLEST))));
            LocalVar wants = t.let("wants", i(0));
            LocalVar stirred = t.let("stirred", strain(t, "s", bs, v(p)));
            t.when(and(gt(v(m), f(0)), not(lt(v(m), v(twice)))),
                    u -> u.when(not(lt(v(stirred), load(params, i(SPLIT)))), w -> w.set(wants, i(1))));
            Expr whole = not(lt(v(m), mul(load(params, i(LARGEST)), f(1 - SAME))));
            t.when(and(and(gt(v(m), f(0)), not(whole)), lt(v(stirred), load(params, i(CALM)))), u -> {
                LocalVar c = u.fetchAtomic("c", AtomicOp.ADD, bs.get("sizeCounts"), i(2), i(1));
                u.store(bs.get("sizeCandidates"), v(c), v(p));
            });
            // A parcel spread wider than the widest splits too.
            t.when(and(and(gt(v(pm), f(0)), not(lt(v(pm), v(twice)))),
                    gt(load(bs.get("spread"), v(p)), load(params, i(WIDEST)))), u -> u.set(wants, i(1)));
            t.when(eq(v(wants), i(1)), w -> {
                LocalVar k = w.fetchAtomic("k", AtomicOp.ADD, bs.get("sizeCounts"), i(1), i(1));
                w.when(lt(v(k), load(bs.get("sizeCounts"), i(0))),
                        r -> r.store(bs.get("sizeChoice"), v(p), add(load(bs.get("sizeFree"), v(k)), i(1))));
            });
        });
        return function("sizeClaim", b);
    }

    /** One invocation a slot: a particle that claimed a slot ({@link #claim}) halved into it, as the class says. */
    static Function split(int nx, int ny, int nz) {
        Bound bs = Bound.of(with(SLOT, "sizeChoice", "sizeParams"));
        Buffer params = bs.get("sizeParams");
        int[] size = {nx, ny, nz};
        Body b = new Body();
        LocalVar p = b.let("p", new Expr.InvocationId());
        b.when(lt(v(p), new Expr.InvocationCount()), t -> {
            LocalVar chose = t.let("chose", load(bs.get("sizeChoice"), v(p)));
            LocalVar parcel = t.let("parcel", load(bs.get("pm"), v(p)));
            t.when(and(gt(v(chose), i(0)), gt(v(parcel), f(0))), u -> splitParcel(u, bs, params, size, v(p),
                    sub(v(chose), i(1)), v(parcel)));
            t.when(and(gt(v(chose), i(0)), not(gt(v(parcel), f(0)))), u -> {
                LocalVar q = u.let("q", sub(v(chose), i(1)));
                for (String field : PARCEL) {
                    u.store(bs.get(field), v(q), f(0));
                }
                LocalVar half = u.let("half", mul(f(0.5), load(bs.get("m"), v(p))));
                // Half a half's radius each way, along a direction the two slots pick.
                LocalVar reach = u.let("reach", mul(f(0.5), radius(v(half), load(params, i(RHO0)))));
                LocalVar[] dir = new LocalVar[3];
                for (int a = 0; a < 3; a++) {
                    dir[a] = u.let("d" + a, sub(mul(f(2), hash01(u, "h" + a, add(mul(v(p), i(3)), i(a)), v(q))), f(1)));
                }
                LocalVar length = u.let("length", max(sqrt(add(add(mul(v(dir[0]), v(dir[0])),
                        mul(v(dir[1]), v(dir[1]))), mul(v(dir[2]), v(dir[2])))), f(1e-6)));
                LocalVar[] h = new LocalVar[3];
                for (int a = 0; a < 3; a++) {
                    h[a] = u.let("o" + a, div(mul(v(dir[a]), v(reach)), v(length)));
                }
                String[] axes = {"x", "y", "z"};
                String[] speeds = {"u", "v", "w"};
                for (int a = 0; a < 3; a++) {
                    LocalVar at = u.let("at" + a, load(bs.get(axes[a]), v(p)));
                    Expr low = f(Flip3.WALL);
                    Expr high = f(size[a] - 1 - Flip3.WALL);
                    u.store(bs.get(axes[a]), v(q), clamp(add(v(at), v(h[a])), low, high));
                    u.store(bs.get(axes[a]), v(p), clamp(sub(v(at), v(h[a])), low, high));
                    // v ± C·h, row a of C.
                    Expr ch = f(0);
                    for (int c = 0; c < 3; c++) {
                        ch = add(ch, mul(load(bs.get(affine(a, c)), v(p)), v(h[c])));
                    }
                    LocalVar turn = u.let("ch" + a, ch);
                    LocalVar speed = u.let("sp" + a, load(bs.get(speeds[a]), v(p)));
                    u.store(bs.get(speeds[a]), v(q), add(v(speed), v(turn)));
                    u.store(bs.get(speeds[a]), v(p), sub(v(speed), v(turn)));
                }
                for (int a = 0; a < 3; a++) {
                    for (int c = 0; c < 3; c++) {
                        u.store(bs.get(affine(a, c)), v(q), load(bs.get(affine(a, c)), v(p)));
                    }
                }
                u.store(bs.get("j"), v(q), load(bs.get("j"), v(p)));
                u.store(bs.get("m"), v(q), v(half));
                u.store(bs.get("m"), v(p), v(half));
            });
        });
        return function("sizeSplit", b);
    }

    /**
     * A parcel {@code p} spread wider than the widest halved into slot {@code q}: half its mass each, either side of where
     * it was by half its spread, along a direction the two slots pick, parting at the speed its drops part at
     * ({@code spread} times its speed) either way, so their momentum is its; each half as spread, with its drops.
     */
    private static void splitParcel(Body u, Bound bs, Buffer params, int[] size, Expr p, Expr q, Expr pm) {
        LocalVar half = u.let("pHalf", mul(f(0.5), pm));
        LocalVar spread = u.let("pSpread", load(bs.get("spread"), p));
        String[] axes = {"x", "y", "z"};
        String[] speeds = {"u", "v", "w"};
        LocalVar[] vel = new LocalVar[3];
        for (int a = 0; a < 3; a++) {
            vel[a] = u.let("pv" + a, load(bs.get(speeds[a]), p));
        }
        LocalVar speed = u.let("pSpeed", sqrt(add(add(mul(v(vel[0]), v(vel[0])), mul(v(vel[1]), v(vel[1]))),
                mul(v(vel[2]), v(vel[2])))));
        LocalVar[] dir = new LocalVar[3];
        for (int a = 0; a < 3; a++) {
            dir[a] = u.let("pd" + a, sub(mul(f(2), hash01(u, "ph" + a, add(mul(p, i(3)), i(a)), q)), f(1)));
        }
        LocalVar length = u.let("pLength", max(sqrt(add(add(mul(v(dir[0]), v(dir[0])), mul(v(dir[1]), v(dir[1]))),
                mul(v(dir[2]), v(dir[2])))), f(1e-6)));
        LocalVar parting = u.let("pParting", mul(load(params, i(SPREAD)), v(speed)));
        for (int a = 0; a < 3; a++) {
            LocalVar unit = u.let("pu" + a, div(v(dir[a]), v(length)));
            LocalVar at = u.let("pat" + a, load(bs.get(axes[a]), p));
            LocalVar off = u.let("poff" + a, mul(mul(f(0.5), v(spread)), v(unit)));
            Expr low = f(Flip3.WALL);
            Expr high = f(size[a] - 1 - Flip3.WALL);
            u.store(bs.get(axes[a]), q, clamp(add(v(at), v(off)), low, high));
            u.store(bs.get(axes[a]), p, clamp(sub(v(at), v(off)), low, high));
            u.store(bs.get(speeds[a]), q, add(v(vel[a]), mul(v(parting), v(unit))));
            u.store(bs.get(speeds[a]), p, sub(v(vel[a]), mul(v(parting), v(unit))));
        }
        for (int a = 0; a < 3; a++) {
            for (int c = 0; c < 3; c++) {
                u.store(bs.get(affine(a, c)), q, f(0));
            }
        }
        u.store(bs.get("j"), q, f(1));
        u.store(bs.get("m"), q, f(0));
        u.store(bs.get("drop"), q, load(bs.get("drop"), p));
        u.store(bs.get("spread"), q, mul(f(0.5), v(spread)));
        u.store(bs.get("spread"), p, mul(f(0.5), v(spread)));
        u.store(bs.get("pm"), q, v(half));
        u.store(bs.get("pm"), p, v(half));
    }

    /**
     * One invocation a slot. A parcel flies for the fluid's {@code every} steps: gravity, and the drag of still air on
     * its drops at their radius (Stokes's and the form drag of a sphere, taken implicitly in {@link #FLIGHT_STEPS}
     * substeps), its spread growing by {@code spread} of the distance it flies. It lands, becoming water again where it
     * is with its velocity, no {@code C} and its rest volume, when it meets a wall, when it would enter the solid (where
     * it was, moving with the solid), or when the grid's mass where it is reaches {@code land} of rest.
     *
     * <p>Water where the grid's mass is under {@code thin} of rest (its own included) is thrown clear: it becomes a
     * parcel of its mass, its drops the radius its speed breaks it to ({@link Breakup#dropRadius}), spread over its own
     * radius.
     */
    static Function fly(int nx, int ny, int nz, boolean solid) {
        Bound bs = solid ? Bound.of(with(SLOT, "gm", "params", "sizeParams", "solid"))
                : Bound.of(with(SLOT, "gm", "params", "sizeParams"));
        Buffer params = bs.get("sizeParams");
        Buffer flip = bs.get("params");
        Buffer gm = bs.get("gm");
        int[] size = {nx, ny, nz};
        String[] axes = {"x", "y", "z"};
        String[] speeds = {"u", "v", "w"};
        Body b = new Body();
        LocalVar p = b.let("p", new Expr.InvocationId());
        b.when(lt(v(p), new Expr.InvocationCount()), t -> {
            LocalVar pm = t.let("pm", load(bs.get("pm"), v(p)));
            LocalVar m = t.let("m", load(bs.get("m"), v(p)));
            LocalVar rho0 = t.let("rho0", load(params, i(RHO0)));
            LocalVar cell = t.let("cell", load(params, i(CELL)));
            t.when(gt(v(pm), f(0)), u -> {
                LocalVar elapsed = u.let("elapsed", mul(load(flip, i(Flip3.DT)), load(params, i(EVERY))));
                LocalVar h = u.let("h", div(v(elapsed), f(FLIGHT_STEPS)));
                LocalVar r = u.let("r", load(bs.get("drop"), v(p)));
                // Stokes's drag, a second's inverse; the Reynolds number, per metre a second of speed; and Newton's
                // drag, per metre a second of speed.
                LocalVar stokes = u.let("stokes", div(f(9 * AIR_VISCOSITY / (2 * Breakup.RHO)), mul(v(r), v(r))));
                LocalVar reynolds = u.let("reynolds", mul(f(2 * AIR_DENSITY / AIR_VISCOSITY), v(r)));
                LocalVar form = u.let("form", div(f(3 * AIR_DENSITY * DRAG / (8 * Breakup.RHO)), v(r)));
                LocalVar[] vel = new LocalVar[3];
                LocalVar[] was = new LocalVar[3];
                for (int a = 0; a < 3; a++) {
                    vel[a] = u.let("vel" + a, load(bs.get(speeds[a]), v(p)));
                    was[a] = u.let("was" + a, load(bs.get(axes[a]), v(p)));
                }
                LocalVar[] at = new LocalVar[3];
                for (int a = 0; a < 3; a++) {
                    at[a] = u.let("at" + a, v(was[a]));
                }
                for (int s = 0; s < FLIGHT_STEPS; s++) {
                    LocalVar speed = u.let("speed" + s, mul(sqrt(add(add(mul(v(vel[0]), v(vel[0])),
                            mul(v(vel[1]), v(vel[1]))), mul(v(vel[2]), v(vel[2])))), v(cell)));
                    // Schiller and Naumann's drag, no less than Newton's: Cd = 24/Re·(1 + 0.15·Re^0.687), ≥ 0.44.
                    LocalVar re = u.let("re" + s, mul(v(reynolds), v(speed)));
                    LocalVar k = u.let("k" + s, max(mul(v(stokes), add(f(1), mul(f(0.15),
                            Expr.MathCall.pow(v(re), f(0.687))))), mul(v(form), v(speed))));
                    for (int a = 0; a < 3; a++) {
                        u.set(vel[a], div(add(v(vel[a]), mul(load(flip, i(Flip3.GX + a)), v(h))),
                                add(f(1), mul(v(k), v(h)))));
                        u.set(at[a], add(v(at[a]), mul(v(vel[a]), v(h))));
                    }
                }
                LocalVar flown = u.let("flown", sqrt(add(add(mul(sub(v(at[0]), v(was[0])), sub(v(at[0]), v(was[0]))),
                        mul(sub(v(at[1]), v(was[1])), sub(v(at[1]), v(was[1])))),
                        mul(sub(v(at[2]), v(was[2])), sub(v(at[2]), v(was[2]))))));
                LocalVar landed = u.let("landed", i(0));
                for (int a = 0; a < 3; a++) {
                    LocalVar axis = at[a];
                    Expr low = f(Flip3.WALL);
                    Expr high = f(size[a] - 1 - Flip3.WALL);
                    u.when(or(lt(v(axis), low), gt(v(axis), high)), w -> {
                        w.set(landed, i(1));
                        w.set(axis, clamp(v(axis), low, high));
                    });
                }
                if (solid) {
                    Buffer body = bs.get("solid");
                    u.when(and(eq(v(landed), i(0)), insideSolid(u, body, v(at[0]), v(at[1]), v(at[2]))), w -> {
                        w.set(landed, i(1));
                        for (int a = 0; a < 3; a++) {
                            w.set(at[a], v(was[a]));
                            w.set(vel[a], load(body, i(10 + a)));
                        }
                    });
                }
                u.when(eq(v(landed), i(0)), w -> w.when(not(lt(density(w, "land", gm, v(at[0]), v(at[1]), v(at[2]),
                        nx, ny, nz), mul(load(params, i(LAND)), v(rho0)))), l -> l.set(landed, i(1))));
                for (int a = 0; a < 3; a++) {
                    u.store(bs.get(axes[a]), v(p), v(at[a]));
                    u.store(bs.get(speeds[a]), v(p), v(vel[a]));
                }
                u.store(bs.get("spread"), v(p), add(load(bs.get("spread"), v(p)),
                        mul(load(params, i(SPREAD)), v(flown))));
                u.when(eq(v(landed), i(1)), w -> {
                    for (int a = 0; a < 3; a++) {
                        for (int c = 0; c < 3; c++) {
                            w.store(bs.get(affine(a, c)), v(p), f(0));
                        }
                    }
                    w.store(bs.get("j"), v(p), f(1));
                    w.store(bs.get("m"), v(p), v(pm));
                    w.store(bs.get("pm"), v(p), f(0));
                    w.store(bs.get("drop"), v(p), f(0));
                    w.store(bs.get("spread"), v(p), f(0));
                });
            });
            // Never at a wall, where the grid holds less mass beside it and water would be taken for thrown.
            Expr clear = null;
            String[] near = {"x", "y", "z"};
            for (int a = 0; a < 3; a++) {
                Expr at = load(bs.get(near[a]), v(p));
                Expr inside = and(gt(at, f(Flip3.WALL + WALL_MARGIN)), lt(at, f(size[a] - 1 - Flip3.WALL - WALL_MARGIN)));
                clear = clear == null ? inside : and(clear, inside);
            }
            // Nor beside the solid, for the same reason: the nodes inside it hold nothing, so water against its faces
            // would be taken for thrown, thrown, land on the face at once and be thrown again, a call after another.
            if (solid) {
                clear = and(clear, not(insideSolid(t, "near", bs.get("solid"), load(bs.get("x"), v(p)),
                        load(bs.get("y"), v(p)), load(bs.get("z"), v(p)), WALL_MARGIN)));
            }
            Expr throwing = and(and(gt(v(m), f(0)), gt(load(params, i(THIN)), f(0))), clear);
            t.when(throwing, u -> {
                LocalVar around = u.let("around", density(u, "thin", gm, load(bs.get("x"), v(p)),
                        load(bs.get("y"), v(p)), load(bs.get("z"), v(p)), nx, ny, nz));
                // Thin enough for any water; or broken to the smallest, and where the surface is not drawn.
                LocalVar under = u.let("under", mul(load(params, i(THIN)), v(rho0)));
                Expr broken = not(gt(v(m), mul(load(params, i(SMALLEST)), f(1 + SAME))));
                u.when(broken, w -> w.set(under, max(v(under), mul(load(params, i(FINE)), v(rho0)))));
                u.when(lt(v(around), v(under)), w -> {
                    LocalVar[] vel = new LocalVar[3];
                    for (int a = 0; a < 3; a++) {
                        vel[a] = w.let("tv" + a, load(bs.get(speeds[a]), v(p)));
                    }
                    LocalVar speed = w.let("tspeed", max(mul(sqrt(add(add(mul(v(vel[0]), v(vel[0])),
                            mul(v(vel[1]), v(vel[1]))), mul(v(vel[2]), v(vel[2])))), v(cell)), f(1e-6)));
                    // Breakup.dropRadius: a splash's drops, or the smallest the energy allows, no larger than rain's.
                    LocalVar smallest = w.let("tsmall", div(f(6 * Breakup.SIGMA / Breakup.RHO),
                            mul(v(speed), v(speed))));
                    w.store(bs.get("drop"), v(p), Body.min(f(Breakup.LARGEST), max(f(Breakup.DROP), v(smallest))));
                    w.store(bs.get("spread"), v(p), radius(v(m), v(rho0)));
                    w.store(bs.get("pm"), v(p), v(m));
                    w.store(bs.get("m"), v(p), f(0));
                    w.store(bs.get("j"), v(p), f(1));
                    for (int a = 0; a < 3; a++) {
                        for (int c = 0; c < 3; c++) {
                            w.store(bs.get(affine(a, c)), v(p), f(0));
                        }
                    }
                });
            });
        });
        return function("sizeFly", b);
    }

    /** The grid's mass at a point, trilinear between the nodes around it, in mass per node. */
    private static Expr density(Body b, String name, Buffer gm, Expr x, Expr y, Expr z, int nx, int ny, int nz) {
        LocalVar fx = b.let(name + "fx", clamp(x, f(0), f(nx - 1.001)));
        LocalVar fy = b.let(name + "fy", clamp(y, f(0), f(ny - 1.001)));
        LocalVar fz = b.let(name + "fz", clamp(z, f(0), f(nz - 1.001)));
        LocalVar ix = b.let(name + "ix", toInt(v(fx)));
        LocalVar iy = b.let(name + "iy", toInt(v(fy)));
        LocalVar iz = b.let(name + "iz", toInt(v(fz)));
        LocalVar tx = b.let(name + "tx", sub(v(fx), toFloat(v(ix))));
        LocalVar ty = b.let(name + "ty", sub(v(fy), toFloat(v(iy))));
        LocalVar tz = b.let(name + "tz", sub(v(fz), toFloat(v(iz))));
        LocalVar sum = b.let(name + "sum", f(0));
        for (int dz = 0; dz < 2; dz++) {
            for (int dy = 0; dy < 2; dy++) {
                for (int dx = 0; dx < 2; dx++) {
                    Expr wx = dx == 0 ? sub(f(1), v(tx)) : v(tx);
                    Expr wy = dy == 0 ? sub(f(1), v(ty)) : v(ty);
                    Expr wz = dz == 0 ? sub(f(1), v(tz)) : v(tz);
                    Expr node = add(mul(add(mul(add(v(iz), i(dz)), i(ny)), add(v(iy), i(dy))), i(nx)),
                            add(v(ix), i(dx)));
                    b.set(sum, add(v(sum), mul(mul(mul(wx, wy), wz), load(gm, node))));
                }
            }
        }
        return v(sum);
    }

    /**
     * Whether a point is inside the solid ({@link Flip3#solid}'s words): its offset from the centre turned into the
     * box's own frame by the conjugate of its orientation, and each axis within the half extent, as the grid has it.
     */
    private static Expr insideSolid(Body t, Buffer solid, Expr x, Expr y, Expr z) {
        return insideSolid(t, "s", solid, x, y, z, 0);
    }

    /** As above, the box grown by {@code margin} nodes on every side, its locals named from {@code name}. */
    private static Expr insideSolid(Body t, String name, Buffer solid, Expr x, Expr y, Expr z, double margin) {
        Expr[] point = {x, y, z};
        LocalVar[] r = new LocalVar[3];
        for (int a = 0; a < 3; a++) {
            r[a] = t.let(name + "r" + a, sub(point[a], load(solid, i(a))));
        }
        LocalVar[] q = new LocalVar[3];
        for (int a = 0; a < 3; a++) {
            q[a] = t.let(name + "q" + a, Body.neg(load(solid, i(3 + a))));
        }
        LocalVar qw = t.let(name + "qw", load(solid, i(6)));
        LocalVar[] c = {
            t.let(name + "c0", add(sub(mul(v(q[1]), v(r[2])), mul(v(q[2]), v(r[1]))), mul(v(qw), v(r[0])))),
            t.let(name + "c1", add(sub(mul(v(q[2]), v(r[0])), mul(v(q[0]), v(r[2]))), mul(v(qw), v(r[1])))),
            t.let(name + "c2", add(sub(mul(v(q[0]), v(r[1])), mul(v(q[1]), v(r[0]))), mul(v(qw), v(r[2]))))};
        Expr[] local = {
            add(v(r[0]), mul(f(2), sub(mul(v(q[1]), v(c[2])), mul(v(q[2]), v(c[1]))))),
            add(v(r[1]), mul(f(2), sub(mul(v(q[2]), v(c[0])), mul(v(q[0]), v(c[2]))))),
            add(v(r[2]), mul(f(2), sub(mul(v(q[0]), v(c[1])), mul(v(q[1]), v(c[0])))))};
        Expr inside = null;
        for (int a = 0; a < 3; a++) {
            Expr within = lt(abs(local[a]), margin > 0 ? add(load(solid, i(7 + a)), f(margin)) : load(solid, i(7 + a)));
            inside = inside == null ? within : and(inside, within);
        }
        return inside;
    }

    /**
     * The first half of a round's choosing, a cell at a time: for each candidate ({@link #claim}) and each of the 27
     * cells around it, the best calm particle in that cell it touches to pair with, as the class says, written to
     * {@code sizeCellBest} as that slot plus one, times four, plus its kind (0 none, 1 to make whole, 2 to merge), and
     * its score to {@code sizeCellScore}. Each invocation takes candidate-and-cell after candidate-and-cell,
     * {@code workers} apart, so a candidate's 27 cells are walked side by side, not one after another: the walk is a
     * chain of loads, each waiting on the last, and 27 cells of it were most of what a call cost. At most {@code cap}
     * candidates a round. After the first round, nothing is done if the round before paired nothing: nothing has changed
     * since, so every choice would be what it was, and none returned.
     */
    static Function chooseCells(int nx, int ny, int nz, int round, int cap, int workers) {
        Bound bs = Bound.of(with(Flip3.PARTICLE, "sizeHeads", "sizeNext", "sizeParams", "sizeCandidates", "sizeCounts",
                "sizeCellBest", "sizeCellScore"));
        Buffer params = bs.get("sizeParams");
        Buffer xs = bs.get("x");
        Buffer ys = bs.get("y");
        Buffer zs = bs.get("z");
        Buffer ms = bs.get("m");
        Body b = new Body();
        LocalVar work = b.let("work", new Expr.InvocationId());
        // Not Body.min: on integers supirvast lowers it to a float FMin, which the validator refuses.
        LocalVar listed = b.let("listed", load(bs.get("sizeCounts"), i(2)));
        b.when(gt(v(listed), i(cap)), t -> t.set(listed, i(cap)));
        LocalVar items = b.let("items", mul(v(listed), i(CELLS)));
        if (round > 0) {
            b.when(not(gt(load(bs.get("sizeCounts"), i(3 + round - 1)), i(0))), t -> t.set(items, i(0)));
        }
        b.loop(lt(v(work), v(items)), t -> {
            LocalVar entry = t.let("entry", div(v(work), i(CELLS)));
            LocalVar around = t.let("around", sub(v(work), mul(v(entry), i(CELLS))));
            LocalVar p = t.let("p", load(bs.get("sizeCandidates"), v(entry)));
            LocalVar best = t.let("best", i(0));
            LocalVar kind = t.let("kind", i(0));
            LocalVar score = t.let("score", f(0));
            LocalVar mp = t.let("mp", load(ms, v(p)));
            Expr whole = not(lt(v(mp), mul(load(params, i(LARGEST)), f(1 - SAME))));
            t.when(and(gt(v(mp), f(0)), not(whole)), u -> {
                LocalVar calm = u.let("calm", load(params, i(CALM)));
                LocalVar largest = u.let("largest", load(params, i(LARGEST)));
                LocalVar rho0 = u.let("rho0", load(params, i(RHO0)));
                u.when(lt(strain(u, "sp", bs, v(p)), v(calm)), w -> {
                    LocalVar x = w.let("x", load(xs, v(p)));
                    LocalVar y = w.let("y", load(ys, v(p)));
                    LocalVar z = w.let("z", load(zs, v(p)));
                    LocalVar rp = w.let("rp", radius(v(mp), v(rho0)));
                    // Touching, or within a node, all the cells looked in are sure to hold: a small piece left over
                    // touches nothing at whole water's spacing, and the next piece may be a node away among whole ones.
                    LocalVar near = w.let("near", f(NEAR));
                    // The cell: (dx, dy, dz) from the candidate's, each −1 to 1, x fastest, as the fold reads them.
                    LocalVar cx = w.let("cx", add(toInt(clamp(v(x), f(0), f(nx - 1))),
                            sub(mod(v(around), i(3)), i(1))));
                    LocalVar cy = w.let("cy", add(toInt(clamp(v(y), f(0), f(ny - 1))),
                            sub(mod(div(v(around), i(3)), i(3)), i(1))));
                    LocalVar cz = w.let("cz", add(toInt(clamp(v(z), f(0), f(nz - 1))),
                            sub(div(v(around), i(9)), i(1))));
                    Expr inside = and(and(and(not(lt(v(cx), i(0))), lt(v(cx), i(nx))),
                            and(not(lt(v(cy), i(0))), lt(v(cy), i(ny)))), and(not(lt(v(cz), i(0))), lt(v(cz), i(nz))));
                    w.when(inside, o -> {
                        LocalVar j = o.let("j", load(bs.get("sizeHeads"),
                                add(mul(add(mul(v(cz), i(ny)), v(cy)), i(nx)), v(cx))));
                        o.loop(gt(v(j), i(0)), l -> {
                            LocalVar q = l.let("q", sub(v(j), i(1)));
                            LocalVar mq = l.let("mq", load(ms, v(q)));
                            // A whole one is neither merged with nor made whole: passed over on its mass alone, as
                            // nearly every one is, before anything costlier is read.
                            Expr partOnly = and(gt(v(mq), f(0)), lt(v(mq), mul(v(largest), f(1 - SAME))));
                            l.when(and(not(eq(v(q), v(p))), partOnly), c -> {
                                LocalVar ex = c.let("ex", sub(load(xs, v(q)), v(x)));
                                LocalVar ey = c.let("ey", sub(load(ys, v(q)), v(y)));
                                LocalVar ez = c.let("ez", sub(load(zs, v(q)), v(z)));
                                LocalVar d = c.let("d", sqrt(add(add(mul(v(ex), v(ex)), mul(v(ey), v(ey))),
                                        mul(v(ez), v(ez)))));
                                LocalVar reach = c.let("r", max(add(v(rp), radius(v(mq), v(rho0))), v(near)));
                                Expr calmToo = lt(strain(c, "sq", bs, v(q)), v(calm));
                                c.when(and(lt(v(d), v(reach)), calmToo), e -> {
                                    LocalVar both = e.let("both", add(v(mp), v(mq)));
                                    Expr fits = not(gt(v(both), mul(v(largest), f(1 + SAME))));
                                    e.when(fits, g -> {
                                        // The lightest pair first, then the nearest.
                                        LocalVar s = g.let("ms", add(v(both), mul(mul(v(largest), f(SAME)), v(d))));
                                        g.when(or(lt(v(kind), i(2)), lt(v(s), v(score))), k -> {
                                            k.set(kind, i(2));
                                            k.set(score, v(s));
                                            k.set(best, v(j));
                                        });
                                    });
                                    // Else one to make whole, the lightest pair first.
                                    e.when(and(not(fits), lt(v(kind), i(2))), g -> {
                                        g.when(or(lt(v(kind), i(1)), lt(v(both), v(score))), k -> {
                                            k.set(kind, i(1));
                                            k.set(score, v(both));
                                            k.set(best, v(j));
                                        });
                                    });
                                });
                            });
                            l.set(j, load(bs.get("sizeNext"), v(q)));
                        });
                    });
                });
            });
            t.store(bs.get("sizeCellBest"), v(work), add(mul(v(best), i(4)), v(kind)));
            t.store(bs.get("sizeCellScore"), v(work), v(score));
            t.set(work, add(v(work), i(workers)));
        });
        return function("sizeChooseCells", b);
    }

    /**
     * The second half: one invocation a candidate, its 27 cells' bests ({@link #chooseCells}) taken in the cells' order
     * by the same rule each cell's walk took its particles by: a merge over a making whole, then the lower score, the
     * first where they are equal. So the choice is what one walk of all 27 cells would have made. Written to its choice
     * as that slot plus one, zero for none. A candidate's choice is written every round it runs, so none is left from
     * the round before; every other slot's is what {@link #list} and {@link #claim} left, which no pair returns: a
     * claim is a stirred particle's, which no candidate chooses, of a slot that was free, which is no candidate. Past
     * {@code cap} candidates, a choice stays zero this call.
     */
    static Function chooseBest(int round, int cap) {
        Bound bs = Bound.of("sizeChoice", "sizeCandidates", "sizeCounts", "sizeCellBest", "sizeCellScore");
        Body b = new Body();
        LocalVar entry = b.let("entry", new Expr.InvocationId());
        Expr looking = and(lt(v(entry), load(bs.get("sizeCounts"), i(2))), lt(v(entry), i(cap)));
        Expr worth = round == 0 ? looking : and(looking, gt(load(bs.get("sizeCounts"), i(3 + round - 1)), i(0)));
        b.when(worth, t -> {
            LocalVar kind = t.let("kind", i(0));
            LocalVar score = t.let("score", f(0));
            LocalVar best = t.let("best", i(0));
            for (int c = 0; c < CELLS; c++) {
                String n = "c" + c;
                Expr at = add(mul(v(entry), i(CELLS)), i(c));
                LocalVar code = t.let(n + "code", load(bs.get("sizeCellBest"), at));
                LocalVar ck = t.let(n + "k", mod(v(code), i(4)));
                LocalVar cs = t.let(n + "s", load(bs.get("sizeCellScore"), at));
                Expr merge = and(eq(v(ck), i(2)), or(lt(v(kind), i(2)), lt(v(cs), v(score))));
                Expr whole = and(and(eq(v(ck), i(1)), lt(v(kind), i(2))), or(lt(v(kind), i(1)), lt(v(cs), v(score))));
                t.when(or(merge, whole), k -> {
                    k.set(kind, v(ck));
                    k.set(score, v(cs));
                    k.set(best, div(v(code), i(4)));
                });
            }
            t.store(bs.get("sizeChoice"), load(bs.get("sizeCandidates"), v(entry)), v(best));
        });
        return function("sizeChooseBest", b);
    }

    /**
     * One invocation a slot: where two particles chose each other ({@link #chooseBest}), the lower slot merges them or makes
     * one whole, writing both, as the class says. No other invocation reads either. Each pair counted, the round's count
     * in {@code sizeCounts}, which the next round's {@link #chooseCells} and {@link #chooseBest} read.
     */
    static Function pair(int round) {
        Bound bs = Bound.of(with(Flip3.PARTICLE, "sizeChoice", "sizeParams", "sizeCounts"));
        Buffer params = bs.get("sizeParams");
        Buffer ms = bs.get("m");
        String[] carried = carried();
        Body b = new Body();
        LocalVar p = b.let("p", new Expr.InvocationId());
        b.when(lt(v(p), new Expr.InvocationCount()), t -> {
            LocalVar chose = t.let("chose", load(bs.get("sizeChoice"), v(p)));
            // chose > p is q ≥ p, and a slot never chooses itself: so p is the lower of the two.
            t.when(gt(v(chose), v(p)), r -> r.when(eq(load(bs.get("sizeChoice"), sub(v(chose), i(1))),
                    add(v(p), i(1))), u -> {
                u.fetchAtomic("paired", AtomicOp.ADD, bs.get("sizeCounts"), i(3 + round), i(1));
                LocalVar q = u.let("q", sub(v(chose), i(1)));
                LocalVar mp = u.let("mp", load(ms, v(p)));
                LocalVar mq = u.let("mq", load(ms, v(q)));
                LocalVar both = u.let("both", add(v(mp), v(mq)));
                LocalVar largest = u.let("largest", load(params, i(LARGEST)));
                u.when(not(gt(v(both), mul(v(largest), f(1 + SAME)))), w -> {
                    for (String field : carried) {
                        Buffer buf = bs.get(field);
                        w.store(buf, v(p), div(add(mul(load(buf, v(p)), v(mp)), mul(load(buf, v(q)), v(mq))), v(both)));
                    }
                    w.store(ms, v(p), v(both));
                    w.store(ms, v(q), f(0));
                });
                u.when(gt(v(both), mul(v(largest), f(1 + SAME))), w -> {
                    // The heavier gives, the lighter takes.
                    w.when(gt(v(mp), v(mq)), k -> topUp(k, "pq", bs, carried, v(q), v(p), v(mq), v(mp), v(largest)));
                    w.when(not(gt(v(mp), v(mq))), k -> topUp(k, "qp", bs, carried, v(p), v(q), v(mp), v(mq), v(largest)));
                });
            }));
        });
        return function("sizePair", b);
    }

    /**
     * The heavier {@code h} made whole from the lighter {@code g}, which gives what it lacks: what that carries arrives at
     * {@code h} as a mass-weighted average, the position included, so the pair's centre of mass stays where it was; {@code g}
     * keeps the rest, where it was, as it was.
     */
    private static void topUp(Body w, String name, Bound bs, String[] carried, Expr g, Expr h, Expr mg, Expr mh,
                              Expr largest) {
        LocalVar moved = w.let(name + "moved", Body.min(max(sub(largest, mh), f(0)), mg));
        LocalVar took = w.let(name + "took", add(mh, v(moved)));
        for (String field : carried) {
            Buffer buf = bs.get(field);
            w.store(buf, h, div(add(mul(load(buf, h), mh), mul(load(buf, g), v(moved))), v(took)));
        }
        w.store(bs.get("m"), h, v(took));
        w.store(bs.get("m"), g, sub(mg, v(moved)));
    }

    // --- pieces ------------------------------------------------------------------------------------------------------

    /** What a merge or an evening-out averages by mass: everything a particle has but its mass. */
    private static String[] carried() {
        List<String> out = new ArrayList<>(List.of(Flip3.PARTICLE));
        out.remove("m");
        return out.toArray(String[]::new);
    }

    private static String affine(int row, int column) {
        return "c" + row + column;
    }

    /** {@code |D|}, the size of the symmetric part of particle {@code p}'s {@code C}, in a second's inverse. */
    private static Expr strain(Body b, String name, Bound bs, Expr p) {
        LocalVar sum = b.let(name + "sum", f(0));
        for (int a = 0; a < 3; a++) {
            for (int c = 0; c < 3; c++) {
                Expr d = mul(f(0.5), add(load(bs.get(affine(a, c)), p), load(bs.get(affine(c, a)), p)));
                LocalVar e = b.let(name + a + c, d);
                b.set(sum, add(v(sum), mul(v(e), v(e))));
            }
        }
        return sqrt(v(sum));
    }

    /** A particle's radius in nodes: a ball of its own volume, {@code ∛(3m/4πρ₀)}. */
    static Expr radius(Expr mass, Expr rho0) {
        return Expr.MathCall.pow(div(mul(f(3 / (4 * Math.PI)), mass), rho0), f(1.0 / 3));
    }

    /** A particle's radius in nodes, on the host, as {@link #radius(Expr, Expr)}. */
    public static double radius(double mass, double rho0) {
        return Math.cbrt(3 * mass / (4 * Math.PI * rho0));
    }

    /** The cell a position is in, row by row as the nodes are. */
    private static Expr cell(Expr x, Expr y, Expr z, int nx, int ny, int nz) {
        Expr cx = toInt(clamp(x, f(0), f(nx - 1)));
        Expr cy = toInt(clamp(y, f(0), f(ny - 1)));
        Expr cz = toInt(clamp(z, f(0), f(nz - 1)));
        return add(mul(add(mul(cz, i(ny)), cy), i(nx)), cx);
    }

    /** A number in {@code [0, 1)} from two integers, by an integer hash. */
    private static Expr hash01(Body b, String name, Expr a, Expr c) {
        LocalVar h = b.let(name + "h", add(add(mul(a, i(1664525)), mul(c, i(1013904223))), i(12345)));
        for (int round = 0; round < 3; round++) {
            b.set(h, bit(BinaryOp.BIT_XOR, v(h), bit(BinaryOp.BIT_AND, bit(BinaryOp.SHIFT_RIGHT, v(h), i(16)),
                    i(0xffff))));
            if (round < 2) {
                b.set(h, mul(v(h), i(0x45d9f3b)));
            }
        }
        return div(toFloat(bit(BinaryOp.BIT_AND, v(h), i(0xffffff))), f(16777216));
    }

    private static Expr bit(BinaryOp op, Expr a, Expr b) {
        return new Expr.Binary(op, a, b);
    }

    private static Function function(String name, Body b) {
        return new Function(name, new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }
}
