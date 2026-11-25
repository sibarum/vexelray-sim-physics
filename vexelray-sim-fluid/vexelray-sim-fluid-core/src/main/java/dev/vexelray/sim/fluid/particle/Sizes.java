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
 * <p>Calm particles that touch (their centres closer than their radii summed) pair off, each choosing one: a pair that
 * fits under the largest together, the lightest such and then the nearest; else the one most different in size from it.
 * Where two chose each other, the lower slot does it for both:
 *
 * <ul>
 *   <li><b>Merge</b>: together under the largest, they become one in the lower slot, at their centre of mass, its
 *       velocity, {@code C} and {@code J} the mass-weighted average of theirs. The other slot is emptied.</li>
 *   <li><b>Even out</b>: else {@code share} of half the difference moves from the heavier to the lighter, carrying the
 *       heavier's velocity, {@code C} and {@code J} with it, and the lighter moves toward the heavier by the share of the
 *       pair's mass it took, so their centre of mass is where it was.</li>
 * </ul>
 *
 * <p>A call runs {@link #ROUNDS} rounds of choosing and pairing, since not every choice is returned.
 *
 * <p>Not for a step with {@link Plastic3} stress or a level of detail: a split copies {@link Flip3#PARTICLE}'s fields
 * only, and moves mass between slots the level of detail does not know about.
 */
public final class Sizes {

    /** {@code [largest, smallest, split, calm, share, rho0]}, see {@link #params}. */
    public static final int PARAM_COUNT = 6;

    static final int LARGEST = 0;
    static final int SMALLEST = 1;
    static final int SPLIT = 2;
    static final int CALM = 3;
    static final int SHARE = 4;
    static final int RHO0 = 5;

    /** Rounds of choosing and pairing a call. */
    public static final int ROUNDS = 4;

    /** Two masses within this share of the largest are the same size, and a pair that sums to within it of the largest fits. */
    static final float SAME = 1e-3f;

    /** The buffers that are integers; the rest are floats. */
    private static final Set<String> INTS = Set.of("sizeHeads", "sizeNext", "sizeFree", "sizeCounts", "sizeChoice");

    private Sizes() {
    }

    /**
     * The parameters as {@code sizeParams} words.
     *
     * @param largest  the largest a particle is, in mass: the mass it was seeded with
     * @param smallest the smallest a split leaves, in mass
     * @param split    how stirred a particle splits at, {@code |D|} in a second's inverse
     * @param calm     how calm it must be to join another, likewise; below {@code split}
     * @param share    the share of the difference a pair evens out by in a round, in {@code (0, 1]}
     * @param rho0     the rest density, in mass per node, as the step's
     */
    public static int[] params(double largest, double smallest, double split, double calm, double share, double rho0) {
        if (!(largest > 0) || !(smallest > 0 && smallest <= largest) || !(calm >= 0 && calm < split)
                || !(share > 0 && share <= 1) || !(rho0 > 0)) {
            throw new IllegalArgumentException("0 < smallest <= largest, 0 <= calm < split, share in (0, 1], rho0 > 0;"
                    + " got largest " + largest + ", smallest " + smallest + ", split " + split + ", calm " + calm
                    + ", share " + share + ", rho0 " + rho0);
        }
        return new int[] {bits(largest), bits(smallest), bits(split), bits(calm), bits(share), bits(rho0)};
    }

    private static int bits(double value) {
        return Float.floatToRawIntBits((float) value);
    }

    /** The buffers these passes add to a step over {@code nodes} nodes and {@code particles} slots. */
    static void buffers(Map<String, BufferSpec> into, int nodes, int particles) {
        into.put("sizeHeads", new BufferSpec("sizeHeads", I32, nodes));
        into.put("sizeNext", new BufferSpec("sizeNext", I32, particles));
        into.put("sizeFree", new BufferSpec("sizeFree", I32, particles));
        into.put("sizeCounts", new BufferSpec("sizeCounts", I32, 2));
        into.put("sizeChoice", new BufferSpec("sizeChoice", I32, particles));
        into.put("sizeParams", new BufferSpec("sizeParams", F32, PARAM_COUNT));
    }

    /** A call: the lists made, the stirred split, then {@link #ROUNDS} rounds of choosing and pairing. */
    static List<Pass> passes(int nx, int ny, int nz, int particles) {
        int nodes = nx * ny * nz;
        List<Pass> out = new ArrayList<>();
        out.add(pass("sizeClear", clear(nodes), Math.max(nodes, 2), "sizeHeads", "sizeCounts"));
        out.add(pass("sizeList", list(nx, ny, nz), particles,
                "x", "y", "z", "m", "sizeHeads", "sizeNext", "sizeFree", "sizeCounts", "sizeChoice"));
        out.add(pass("sizeClaim", claim(), particles, with(Flip3.PARTICLE, "sizeFree", "sizeCounts", "sizeChoice",
                "sizeParams")));
        out.add(pass("sizeSplit", split(nx, ny, nz), particles, with(Flip3.PARTICLE, "sizeChoice", "sizeParams")));
        for (int round = 0; round < ROUNDS; round++) {
            out.add(pass("sizeChoose" + round, choose(nx, ny, nz), particles,
                    with(Flip3.PARTICLE, "sizeHeads", "sizeNext", "sizeChoice", "sizeParams")));
            out.add(pass("sizePair" + round, pair(), particles, with(Flip3.PARTICLE, "sizeChoice", "sizeParams")));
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

    /** One invocation a node: its list emptied; the first two also zero the free and claimed counts. */
    static Function clear(int nodes) {
        Bound bs = Bound.of("sizeHeads", "sizeCounts");
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(lt(v(c), i(nodes)), t -> t.store(bs.get("sizeHeads"), v(c), i(0)));
        b.when(lt(v(c), i(2)), t -> t.store(bs.get("sizeCounts"), v(c), i(0)));
        return function("sizeClear", b);
    }

    /**
     * One invocation a slot: a particle put at the head of its cell's list (a slot as its index plus one, zero ending
     * a list), an empty slot on the free list; and every slot's choice cleared.
     */
    static Function list(int nx, int ny, int nz) {
        Bound bs = Bound.of("x", "y", "z", "m", "sizeHeads", "sizeNext", "sizeFree", "sizeCounts", "sizeChoice");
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
            t.when(not(gt(v(m), f(0))), u -> {
                LocalVar at = u.fetchAtomic("at", AtomicOp.ADD, bs.get("sizeCounts"), i(0), i(1));
                u.store(bs.get("sizeFree"), v(at), v(p));
            });
        });
        return function("sizeList", b);
    }

    /**
     * One invocation a slot: a stirred particle big enough to halve claims a free slot, written to its choice as the
     * slot plus one. Claimed here and filled by {@link #split}, so no slot is read while it is written.
     */
    static Function claim() {
        Bound bs = Bound.of(with(Flip3.PARTICLE, "sizeFree", "sizeCounts", "sizeChoice", "sizeParams"));
        Buffer params = bs.get("sizeParams");
        Body b = new Body();
        LocalVar p = b.let("p", new Expr.InvocationId());
        b.when(lt(v(p), new Expr.InvocationCount()), t -> {
            LocalVar m = t.let("m", load(bs.get("m"), v(p)));
            Expr big = not(lt(v(m), mul(f(2 * (1 - SAME)), load(params, i(SMALLEST)))));
            t.when(and(gt(v(m), f(0)), big), u -> {
                LocalVar stirred = u.let("stirred", strain(u, "s", bs, v(p)));
                u.when(not(lt(v(stirred), load(params, i(SPLIT)))), w -> {
                    LocalVar k = w.fetchAtomic("k", AtomicOp.ADD, bs.get("sizeCounts"), i(1), i(1));
                    w.when(lt(v(k), load(bs.get("sizeCounts"), i(0))),
                            r -> r.store(bs.get("sizeChoice"), v(p), add(load(bs.get("sizeFree"), v(k)), i(1))));
                });
            });
        });
        return function("sizeClaim", b);
    }

    /** One invocation a slot: a particle that claimed a slot ({@link #claim}) halved into it, as the class says. */
    static Function split(int nx, int ny, int nz) {
        Bound bs = Bound.of(with(Flip3.PARTICLE, "sizeChoice", "sizeParams"));
        Buffer params = bs.get("sizeParams");
        int[] size = {nx, ny, nz};
        Body b = new Body();
        LocalVar p = b.let("p", new Expr.InvocationId());
        b.when(lt(v(p), new Expr.InvocationCount()), t -> {
            LocalVar chose = t.let("chose", load(bs.get("sizeChoice"), v(p)));
            t.when(gt(v(chose), i(0)), u -> {
                LocalVar q = u.let("q", sub(v(chose), i(1)));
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
     * One invocation a slot: a calm particle chooses one calm particle it touches to pair with this round, as the class
     * says, written to its choice as that slot plus one; zero for none, and for every particle that is not calm.
     */
    static Function choose(int nx, int ny, int nz) {
        Bound bs = Bound.of(with(Flip3.PARTICLE, "sizeHeads", "sizeNext", "sizeChoice", "sizeParams"));
        Buffer params = bs.get("sizeParams");
        Buffer xs = bs.get("x");
        Buffer ys = bs.get("y");
        Buffer zs = bs.get("z");
        Buffer ms = bs.get("m");
        Body b = new Body();
        LocalVar p = b.let("p", new Expr.InvocationId());
        b.when(lt(v(p), new Expr.InvocationCount()), t -> {
            LocalVar best = t.let("best", i(0));
            LocalVar mp = t.let("mp", load(ms, v(p)));
            t.when(gt(v(mp), f(0)), u -> {
                LocalVar calm = u.let("calm", load(params, i(CALM)));
                LocalVar largest = u.let("largest", load(params, i(LARGEST)));
                LocalVar rho0 = u.let("rho0", load(params, i(RHO0)));
                u.when(lt(strain(u, "sp", bs, v(p)), v(calm)), w -> {
                    LocalVar x = w.let("x", load(xs, v(p)));
                    LocalVar y = w.let("y", load(ys, v(p)));
                    LocalVar z = w.let("z", load(zs, v(p)));
                    LocalVar rp = w.let("rp", radius(v(mp), v(rho0)));
                    // The kind of the best so far: 0 none, 1 to even out with, 2 to merge with; and its score.
                    LocalVar kind = w.let("kind", i(0));
                    LocalVar score = w.let("score", f(0));
                    LocalVar cx = w.let("cx", toInt(clamp(v(x), f(0), f(nx - 1))));
                    LocalVar cy = w.let("cy", toInt(clamp(v(y), f(0), f(ny - 1))));
                    LocalVar cz = w.let("cz", toInt(clamp(v(z), f(0), f(nz - 1))));
                    for (int dz = -1; dz <= 1; dz++) {
                        for (int dy = -1; dy <= 1; dy++) {
                            for (int dx = -1; dx <= 1; dx++) {
                                String n = "n" + (dx + 1) + (dy + 1) + (dz + 1);
                                Expr ix = add(v(cx), i(dx));
                                Expr iy = add(v(cy), i(dy));
                                Expr iz = add(v(cz), i(dz));
                                Expr inside = and(and(and(not(lt(ix, i(0))), lt(ix, i(nx))),
                                        and(not(lt(iy, i(0))), lt(iy, i(ny)))), and(not(lt(iz, i(0))), lt(iz, i(nz))));
                                w.when(inside, o -> {
                                    LocalVar j = o.let(n + "j", load(bs.get("sizeHeads"),
                                            add(mul(add(mul(iz, i(ny)), iy), i(nx)), ix)));
                                    o.loop(gt(v(j), i(0)), l -> {
                                        LocalVar q = l.let(n + "q", sub(v(j), i(1)));
                                        LocalVar mq = l.let(n + "mq", load(ms, v(q)));
                                        l.when(and(not(eq(v(q), v(p))), gt(v(mq), f(0))), c -> {
                                            LocalVar ex = c.let(n + "ex", sub(load(xs, v(q)), v(x)));
                                            LocalVar ey = c.let(n + "ey", sub(load(ys, v(q)), v(y)));
                                            LocalVar ez = c.let(n + "ez", sub(load(zs, v(q)), v(z)));
                                            LocalVar d = c.let(n + "d", sqrt(add(add(mul(v(ex), v(ex)),
                                                    mul(v(ey), v(ey))), mul(v(ez), v(ez)))));
                                            LocalVar reach = c.let(n + "r", add(v(rp), radius(v(mq), v(rho0))));
                                            Expr calmToo = lt(strain(c, n + "s", bs, v(q)), v(calm));
                                            c.when(and(lt(v(d), v(reach)), calmToo), e -> {
                                                LocalVar both = e.let(n + "both", add(v(mp), v(mq)));
                                                Expr fits = not(gt(v(both), mul(v(largest), f(1 + SAME))));
                                                e.when(fits, g -> {
                                                    // The lightest pair first, then the nearest.
                                                    LocalVar s = g.let(n + "ms",
                                                            add(v(both), mul(mul(v(largest), f(SAME)), v(d))));
                                                    g.when(or(lt(v(kind), i(2)), lt(v(s), v(score))), k -> {
                                                        k.set(kind, i(2));
                                                        k.set(score, v(s));
                                                        k.set(best, v(j));
                                                    });
                                                });
                                                LocalVar apart = e.let(n + "apart", abs(sub(v(mp), v(mq))));
                                                Expr differs = gt(v(apart), mul(v(largest), f(SAME)));
                                                e.when(and(and(not(fits), differs), lt(v(kind), i(2))), g -> {
                                                    g.when(or(lt(v(kind), i(1)), gt(v(apart), v(score))), k -> {
                                                        k.set(kind, i(1));
                                                        k.set(score, v(apart));
                                                        k.set(best, v(j));
                                                    });
                                                });
                                            });
                                        });
                                        l.set(j, load(bs.get("sizeNext"), v(q)));
                                    });
                                });
                            }
                        }
                    }
                });
            });
            t.store(bs.get("sizeChoice"), v(p), v(best));
        });
        return function("sizeChoose", b);
    }

    /**
     * One invocation a slot: where two particles chose each other ({@link #choose}), the lower slot merges them or evens
     * them out, writing both, as the class says. No other invocation reads either.
     */
    static Function pair() {
        Bound bs = Bound.of(with(Flip3.PARTICLE, "sizeChoice", "sizeParams"));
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
                    w.when(gt(v(mp), v(mq)), k -> evenOut(k, "pq", bs, params, carried, v(p), v(q), v(mp), v(mq)));
                    w.when(not(gt(v(mp), v(mq))), k -> evenOut(k, "qp", bs, params, carried, v(q), v(p), v(mq), v(mp)));
                });
            }));
        });
        return function("sizePair", b);
    }

    /**
     * {@code share} of half the difference moved from {@code h} to the lighter {@code l}: what it carries arrives as a
     * mass-weighted average, the position included, so the pair's centre of mass stays where it was.
     */
    private static void evenOut(Body w, String name, Bound bs, Buffer params, String[] carried, Expr h, Expr l, Expr mh,
                                Expr ml) {
        LocalVar moved = w.let(name + "moved", mul(mul(f(0.5), load(params, i(SHARE))), sub(mh, ml)));
        LocalVar took = w.let(name + "took", add(ml, v(moved)));
        for (String field : carried) {
            Buffer buf = bs.get(field);
            w.store(buf, l, div(add(mul(load(buf, l), ml), mul(load(buf, h), v(moved))), v(took)));
        }
        w.store(bs.get("m"), l, v(took));
        w.store(bs.get("m"), h, sub(mh, v(moved)));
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
