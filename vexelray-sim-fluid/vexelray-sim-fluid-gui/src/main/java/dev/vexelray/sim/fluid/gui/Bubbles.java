package dev.vexelray.sim.fluid.gui;

import dev.supirvast.vastir.build.Body;
import dev.supirvast.vastir.core.AtomicOp;
import dev.supirvast.vastir.core.BinaryOp;
import dev.supirvast.vastir.core.Buffer;
import dev.supirvast.vastir.core.Expr;
import dev.supirvast.vastir.core.Function;
import dev.supirvast.vastir.core.LocalVar;
import dev.supirvast.vastir.tools.ResidentBuffer;
import dev.supirvast.vastir.type.Type;
import dev.vexelray.sim.fluid.particle.Flip3;

import java.util.List;
import java.util.Random;

import static dev.supirvast.vastir.build.Body.F32;
import static dev.supirvast.vastir.build.Body.I32;
import static dev.supirvast.vastir.build.Body.add;
import static dev.supirvast.vastir.build.Body.abs;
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
import static dev.supirvast.vastir.build.Body.min;
import static dev.supirvast.vastir.build.Body.mix;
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
 * Air the water has trapped, as bubbles: made where water strikes water fast, rising through it at their own speed, then
 * floating on the surface, where they draw together into rafts and burst. Each is a particle of its own, beside the
 * fluid's, moved on the device each time the light is worked out ({@link Caustics}) and kept after it in the same
 * buffer, so a picture of the surface and its bubbles are of one step. The bubbles move with the water; the water does
 * not feel them.
 *
 * <p>It is the diffuse-particle model of Ihmsen, Akinci, Akinci and Teschner, <i>Unified spray, foam and air bubbles
 * for particle-based fluids</i> (The Visual Computer, 2012): air is entrained where the flow says it is, and what is
 * entrained is not simulated as fluid but carried by it, each by the physics of its own kind. Here the kinds are a
 * bubble under the surface and one on it, and the second is given what that paper leaves out, the capillary attraction
 * that gathers floating bubbles into rafts.
 *
 * <h2>Made</h2>
 *
 * A fluid particle at the surface, within {@link #BAND} below it, plunging down through it faster than {@link #SLOW},
 * entrains air at a rate rising to {@link #RATE} a second at {@link #FAST}: water striking water, a jet plunging, a
 * sheet falling back. Water sliding along the surface, however fast, as round a box spun in it, traps none. The bubble
 * is made where the particle is, held under the surface, in a slot taken round a ring of {@link #CAP}: when the ring is
 * full the oldest is overwritten.
 *
 * <h2>Sized</h2>
 *
 * A bubble starts at its slot's radius, drawn once, from a log-normal of median {@link #MEDIAN} and spread
 * {@link #SPREAD}, held between {@link #SMALLEST} and {@link #LARGEST}: what a splash leaves is a range of sizes, not one.
 * The radius is then the bubble's own ({@link #RADIUS}), and grows when it takes another in; its rise and how deep it
 * dimples the surface are worked out from it where they are needed.
 *
 * <h2>Rising</h2>
 *
 * A bubble's inertia is negligible against the water's drag, so it moves at the water's velocity (the grid's, read
 * where it is) plus its terminal rise. The rise is Stokes's for a rigid sphere ({@code 2gR²/9ν}, tap water's surface
 * being contaminated enough to hold a small bubble rigid) blended into Mendelson's wave analogy
 * ({@code √(2.14σ/ρd + 0.505gd)}) for the larger ones: about 2 cm/s at a tenth of a millimetre, 29 cm/s at one, and
 * 23 cm/s at three, as measured. At the surface it floats.
 *
 * <h2>Floating</h2>
 *
 * A floating bubble is held at the surface, its centre on it, and carried by the water just under it. It weighs nothing,
 * so its buoyancy, the weight of the water its lower half displaces, is held by the surface pulled down around it: a
 * meniscus whose depth, at the capillary length {@code ℓc = √(σ/ρg)} (2.7 mm for water), is {@code q = R³/3ℓc²}. Two such
 * dimples draw each other together, the Cheerios effect: with a force
 *
 * <pre>F = 2πσ · q₁ q₂ · K₁(d/ℓc) / ℓc</pre>
 *
 * between bubbles {@code d} apart (Vella and Mahadevan, <i>The "Cheerios effect"</i>, Am. J. Phys. 73, 2005; Kralchevsky
 * and Nagayama for the linearised meniscus). It goes as the cube of each radius, so a large pair draws far harder than a
 * small one: the large gather at a raft's middle and the small are left at its rim, which is the sorting rafts of mixed
 * bubbles show. The pull is resisted by the water's drag, {@code 6πμR}, and with no inertia worth keeping a bubble moves
 * at the speed that balances them. Touching bubbles cannot close: the contacts are solved at the speed's level
 * ({@link #contact}), each push equal and opposite and each bubble giving way inversely to its drag, so a large bubble
 * pulled in shoves small ones aside and a clump can rearrange, though it sorts only weakly here. All of it is
 * worked in {@link #SUBSTEPS} rounds a step, among the bubbles a node's cell or one beside it holds: past a node, two
 * centimetres, eight capillary lengths, the pull is nothing.
 *
 * <p>The water wets the pool's walls and the solid's sides ({@link #CONTACT_ANGLE}), so it rises up them, by
 * {@link #RISE} where it meets them and falling away as {@code e^(−s/ℓc)}, and a floating bubble climbs that slope as it
 * climbs another bubble's: {@code 2πσ·q·|∇h|}. So bubbles gather along the walls and against the box, held there by the
 * walls and by the box's side as a contact.
 *
 * <h2>Merging and bursting</h2>
 *
 * Two floating bubbles touching share a film, which drains until it breaks and they are one ({@link #choose},
 * {@link #merge}): at random, one in {@link #MERGE_TIME} seconds a pair, the larger taking the smaller in, its radius
 * {@code ∛(r₁³ + r₂³)} so the air of both is kept. A floating bubble's own film fails at random too, at a rate that goes as
 * its area, so its mean lifetime is {@code LIFE·(MEDIAN/R)²}: a bubble grown by merging bursts the sooner for it, and
 * one of a few centimetres within seconds. A rising bubble the solid takes in, or one left out of the water, is gone at
 * once.
 *
 * <h2>Where</h2>
 *
 * After the light ({@link Caustics#words}): {@link #HEADER} words, the first the number of slots as a float, then
 * {@link #SHOWN} words a slot, {@code x, y, z} in nodes and its radius in nodes, the radius zero for an empty slot and
 * negative for one still rising, under the water.
 */
public final class Bubbles {

    /** How many bubbles there are at most: the ring of slots, a power of two. */
    public static final int CAP = 16384;

    /** The words before the bubbles: their number, then padding to a whole four. */
    static final int HEADER = 4;

    /** The words a bubble takes where it is shown: where, in nodes, and its radius in nodes. */
    static final int SHOWN = 4;

    /**
     * The words a bubble's state takes: {@code x, y, z} in nodes, its kind, its age on the surface, its move this pass in
     * nodes (5, 6), the same again for the contacts' passes to write while they read the first (7, 8), and its radius in
     * metres ({@link #RADIUS}), which grows when it takes in another.
     */
    static final int STATE = 10;

    /** Where in a bubble's state its radius is, in metres. */
    static final int RADIUS = 9;

    /** The words a slot's traits take: the radius a bubble made in it starts at, in metres. */
    static final int TRAIT = 1;

    /**
     * The run's parameters: the seconds since the last, a node in metres, the run's count, what is on, as bits
     * ({@link #BURST} and {@link #MERGE}, both unless a test holds one still); then the air let out of the floor this run
     * ({@link #release}): where, {@code x, z} in nodes, how many bubbles, and over how wide a disc, in nodes.
     */
    static final int PARAMS = 8;

    /** The most bubbles a run lets out of the floor. */
    static final int MOST_RELEASED = 256;

    /**
     * How likely a bubble is to burst as it reaches the surface, by its cap's area: {@code 1 − e^(−ARRIVE·R²)}, half at the
     * median radius. The rest float. A bubble's film is thinnest as it first breaks the surface, and a larger cap has more
     * of it to fail.
     */
    static final double ARRIVE = Math.log(2) / (Bubbles.MEDIAN * Bubbles.MEDIAN);

    /** The bit that lets floating bubbles burst. */
    static final int BURST = 1;

    /** The bit that lets touching bubbles merge. */
    static final int MERGE = 2;

    /**
     * How long two floating bubbles touching take to merge, on average, in seconds: the film between them drains and
     * breaks, and the two are one, their air together. Tap water's surfactants slow it to seconds; clean water's takes
     * milliseconds. A tuning, as how much air is entrained is.
     */
    static final double MERGE_TIME = 2;

    /** The passes a step the floating bubbles draw together and are pushed apart in. */
    static final int SUBSTEPS = 4;

    /** The separating passes after each pull: enough that a raft the pull packs is left only touching. */
    static final int SEPARATIONS = 12;

    static final float EMPTY = 0;
    static final float RISING = 1;
    static final float FLOATING = 2;

    /** Water's surface tension, density and viscosity, and gravity, in SI. */
    static final double SIGMA = 0.072;
    static final double RHO = 1000;
    static final double MU = 1.0e-3;
    static final double NU = MU / RHO;
    static final double G = 9.81;
    /** The capillary length, {@code √(σ/ρg)}: past a few of it the surface has forgotten a dimple. */
    static final double CAPILLARY = Math.sqrt(SIGMA / (RHO * G));

    /** The radii: a log-normal's median and spread, and where it is cut, in metres. */
    static final double MEDIAN = 0.003;
    static final double SPREAD = 0.6;
    static final double SMALLEST = 0.0008;
    static final double LARGEST = 0.012;

    /**
     * A floating bubble's mean lifetime at the median radius, in seconds: tap water's, whose surfactants slow a film's
     * draining to tens of seconds where clean water's breaks in a few. Its film fails at random, at a rate that goes as
     * its area, so the mean goes as {@code LIFE·(MEDIAN/R)²}: a bubble twice the median lasts a quarter as long, and one
     * grown by merging to a few centimetres, seconds at most.
     */
    static final double LIFE = 20;

    /**
     * The speeds at which water plunging down through the surface starts to entrain air, and entrains it fully, in metres
     * a second: low, because the grid smears a plunge over a node and more, so water falling back reads slower there
     * than it falls.
     */
    static final double SLOW = 0.2;
    static final double FAST = 1.0;
    /** How many bubbles a surface particle makes a second at {@link #FAST}. */
    static final double RATE = 150;
    /** How far under the surface a particle entrains air, in metres; and how far over it, a crest's. */
    static final double BAND = 0.02;
    static final double OVER = 0.005;

    /** The furthest the pull moves a floating bubble in a pass, as a share of its radius: held, so it never overshoots. */
    static final double STRIDE = 0.25;

    /** How near, as a share of their radii, two bubbles are to count as touching, so neither moves into the other. */
    static final double TOUCH = 0.02;

    /** The contacts' passes a pull, an even number so the last writes the moves where they are applied. */
    static final int CONTACTS = 16;

    /** How much of what it should give way by a bubble gives in a contacts' pass: under one, as it may have several. */
    static final double RELAX = 0.5;

    /** How many contacts a bubble keeps a round: room for small ones packed round a large one. */
    static final int MOST_CONTACTS = 24;

    /**
     * How near, as a share of their radii, two bubbles are listed as contacts for a round: wider than {@link #TOUCH},
     * so a pair that meets during the round is on the list.
     */
    static final double NEAR = 0.15;

    /**
     * The angle water meets the pool's lining and the solid's sides at: about glass's, 30°, wetted, so the water rises up
     * them, and a bubble, being light, climbs to them as it climbs to another bubble.
     */
    static final double CONTACT_ANGLE = Math.toRadians(30);

    /** How high the water rises where it meets a wall: {@code ℓc·√(2(1 − sin θ))}, one capillary length at 30°. */
    static final double RISE = CAPILLARY * Math.sqrt(2 * (1 - Math.sin(CONTACT_ANGLE)));

    private Bubbles() {
    }

    /**
     * The words the bubbles of {@code cap} slots take after the light, over a grid of {@code columns} columns: the
     * slots, then the surface's height a column, which the drawing bends a rising bubble's sight line through
     * ({@link #heights}). None for none.
     */
    public static int words(int cap, int columns) {
        return cap > 0 ? HEADER + SHOWN * cap + columns : 0;
    }

    /** Where in the bubbles' words the surface's heights begin, a column each, row by row of {@code nx}, in nodes. */
    static int heights(int cap) {
        return HEADER + SHOWN * cap;
    }

    /**
     * The fluid the bubbles come from and move with, its own buffers, read where they are.
     *
     * @param x,y,z      where each particle is, in nodes
     * @param u,v,w      how it moves, in nodes a second
     * @param m          its mass: a slot with none is empty
     * @param gu,gv,gw   the grid's velocity at each node, in nodes a second
     * @param particles  how many particle slots
     * @param cap        how many bubbles, a power of two
     */
    public record Source(ResidentBuffer x, ResidentBuffer y, ResidentBuffer z, ResidentBuffer u, ResidentBuffer v,
                         ResidentBuffer w, ResidentBuffer m, ResidentBuffer gu, ResidentBuffer gv, ResidentBuffer gw,
                         int particles, int cap) {

        public Source {
            if (cap <= 0 || Integer.bitCount(cap) != 1) {
                throw new IllegalArgumentException("the bubbles' slots are a ring, a power of two: " + cap);
            }
        }

        List<ResidentBuffer> particleBuffers() {
            return List.of(x, y, z, u, v, w, m);
        }

        List<ResidentBuffer> grid() {
            return List.of(gu, gv, gw);
        }
    }

    /** The names the particle buffers are bound by, in {@link Source#particleBuffers} order. */
    static final String[] PARTICLE = {"x", "y", "z", "u", "v", "w", "m"};

    // --- on the host ---------------------------------------------------------------------------------------------

    /** A bubble's terminal rise through still water, in metres a second: Stokes's, blended into Mendelson's. */
    static double rise(double radius) {
        double stokes = 2 * G * radius * radius / (9 * NU);
        double d = 2 * radius;
        double wave = Math.sqrt(2.14 * SIGMA / (RHO * d) + 0.505 * G * d);
        return 1 / Math.sqrt(1 / (stokes * stokes) + 1 / (wave * wave));
    }

    /** How deep a floating bubble dimples the surface around it: {@code R³/3ℓc²}, in metres. */
    static double meniscus(double radius) {
        return radius * radius * radius / (3 * CAPILLARY * CAPILLARY);
    }

    /** The capillary pull between two floating bubbles {@code d} metres apart, in newtons. */
    static double pull(double r1, double r2, double d) {
        double x = d / CAPILLARY;
        return 2 * Math.PI * SIGMA * meniscus(r1) * meniscus(r2) * besselK1(x) / CAPILLARY;
    }

    /** {@code K₁(x)}, near enough: {@code 1/x} close in, {@code √(π/2x)·e^−x} far out, and between them smoothly. */
    static double besselK1(double x) {
        return Math.exp(-x) * Math.sqrt(1 + Math.PI * x / 2) / x;
    }

    /**
     * Each slot's traits, drawn once: the radius a bubble made in it starts at, as float bits ready to be written.
     */
    static int[] traits(int cap, long seed) {
        Random random = new Random(seed);
        int[] words = new int[cap * TRAIT];
        for (int s = 0; s < cap; s++) {
            double r = MEDIAN * Math.exp(SPREAD * random.nextGaussian());
            words[s * TRAIT] = Float.floatToRawIntBits((float) Math.max(SMALLEST, Math.min(LARGEST, r)));
        }
        return words;
    }

    /** A floating bubble's mean lifetime at {@code radius}, in seconds: {@code LIFE·(MEDIAN/R)²}. */
    static double lifetime(double radius) {
        return LIFE * (MEDIAN / radius) * (MEDIAN / radius);
    }

    /** The radius of the bubble two make when they merge, their air together: {@code ∛(r₁³ + r₂³)}. */
    static double merged(double r1, double r2) {
        return Math.cbrt(r1 * r1 * r1 + r2 * r2 * r2);
    }

    /** {@link #rise(double)} on the device, for a radius in metres. */
    private static Expr rise(Body b, String name, Expr radius) {
        LocalVar r = b.let(name + "r", radius);
        LocalVar stokes = b.let(name + "stokes", div(mul(f(2 * G), mul(v(r), v(r))), f(9 * NU)));
        LocalVar wave2 = b.let(name + "wave2", add(div(f(2.14 * SIGMA / (2 * RHO)), v(r)), mul(f(0.505 * G * 2), v(r))));
        return div(f(1), sqrt(add(div(f(1), mul(v(stokes), v(stokes))), div(f(1), v(wave2)))));
    }

    /** {@link #meniscus(double)} on the device: {@code R³/3ℓc²}. */
    private static Expr meniscus(Expr radius) {
        return div(mul(mul(radius, radius), radius), f(3 * CAPILLARY * CAPILLARY));
    }

    // --- on the device -------------------------------------------------------------------------------------------

    /**
     * One invocation a fluid particle: if it entrains air, a bubble made where it is, in the next slot round the ring.
     * Bindings: the surface's heights {@code smooth} (0), the bubbles' {@code state} (1), the slots' {@code traits} (2),
     * the ring's {@code counter} (3), the run's {@code bubbleParams} (4), the particles ({@link #PARTICLE}, 5 to 11).
     */
    static Function spawn(int nx, int nz, int particles, int cap) {
        Buffer smooth = new Buffer("smooth", 0, F32);
        Buffer state = new Buffer("state", 1, F32);
        Buffer traits = new Buffer("traits", 2, F32);
        Buffer counter = new Buffer("counter", 3, I32);
        Buffer param = new Buffer("bubbleParams", 4, F32);
        Buffer[] p = new Buffer[PARTICLE.length];
        for (int k = 0; k < p.length; k++) {
            p[k] = new Buffer(PARTICLE[k], 5 + k, F32);
        }
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(and(lt(v(c), i(particles)), gt(load(p[6], v(c)), f(0))), t -> {
            LocalVar dt = t.let("dt", load(param, i(0)));
            LocalVar metres = t.let("metres", load(param, i(1)));
            LocalVar x = t.let("x", load(p[0], v(c)));
            LocalVar y = t.let("y", load(p[1], v(c)));
            LocalVar z = t.let("z", load(p[2], v(c)));
            LocalVar h = t.let("h", height(t, "h", smooth, v(x), v(z), nx, nz));
            LocalVar below = t.let("below", mul(sub(v(h), v(y)), v(metres)));
            // Water plunging down through the surface traps air; water sliding along it, however fast, does not.
            LocalVar speed = t.let("speed", mul(neg(load(p[4], v(c))), v(metres)));
            t.when(and(and(gt(v(below), f(-OVER)), lt(v(below), f(BAND))), gt(v(speed), f(SLOW))), s -> {
                LocalVar chance = s.let("chance", mul(mul(f(RATE), v(dt)),
                        clamp(div(sub(v(speed), f(SLOW)), f(FAST - SLOW)), f(0), f(1))));
                LocalVar roll = s.let("roll", hash01(s, "roll", v(c), toInt(load(param, i(2)))));
                s.when(lt(v(roll), v(chance)), r -> {
                    LocalVar taken = r.fetchAtomic("taken", AtomicOp.ADD, counter, i(0), i(1));
                    LocalVar slot = r.let("slot", bitAnd(v(taken), i(cap - 1)));
                    LocalVar base = r.let("base", mul(v(slot), i(STATE)));
                    LocalVar size = r.let("size", load(traits, mul(v(slot), i(TRAIT))));
                    LocalVar radius = r.let("radius", div(v(size), v(metres)));
                    r.store(state, v(base), v(x));
                    r.store(state, add(v(base), i(1)), min(v(y), sub(v(h), v(radius))));
                    r.store(state, add(v(base), i(2)), v(z));
                    r.store(state, add(v(base), i(3)), f(RISING));
                    r.store(state, add(v(base), i(4)), f(0));
                    r.store(state, add(v(base), i(5)), f(0));
                    r.store(state, add(v(base), i(6)), f(0));
                    r.store(state, add(v(base), i(RADIUS)), v(size));
                });
            });
        });
        return new Function("bubblesSpawn", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /**
     * One invocation each for as many bubbles as the run lets out of the floor ({@link Caustics#air}): each a slot round
     * the ring, its radius the slot's, rising from a radius over the floor at a point strewn over a disc of the run's
     * spread around the run's {@code x, z}, as from an air stone. Bindings: {@code state} (0), {@code traits} (1), the
     * ring's {@code counter} (2), {@code bubbleParams} (3).
     */
    static Function release(int cap) {
        Buffer state = new Buffer("state", 0, F32);
        Buffer traits = new Buffer("traits", 1, F32);
        Buffer counter = new Buffer("counter", 2, I32);
        Buffer param = new Buffer("bubbleParams", 3, F32);
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(lt(toFloat(v(c)), load(param, i(6))), t -> {
            LocalVar run = t.let("run", toInt(load(param, i(2))));
            LocalVar metres = t.let("metres", load(param, i(1)));
            // Strewn evenly over the disc: a turn and the square root of a share of its area.
            LocalVar turn = t.let("turn", mul(f(2 * Math.PI), hash01(t, "turn", add(v(c), i(cap)), v(run))));
            LocalVar out = t.let("out", mul(load(param, i(7)),
                    sqrt(hash01(t, "out", add(v(c), i(2 * cap)), v(run)))));
            LocalVar taken = t.fetchAtomic("taken", AtomicOp.ADD, counter, i(0), i(1));
            LocalVar slot = t.let("slot", bitAnd(v(taken), i(cap - 1)));
            LocalVar base = t.let("base", mul(v(slot), i(STATE)));
            LocalVar size = t.let("size", load(traits, mul(v(slot), i(TRAIT))));
            t.store(state, v(base), add(load(param, i(4)), mul(v(out), Expr.MathCall.cos(v(turn)))));
            t.store(state, add(v(base), i(1)), add(f(Flip3.WALL), div(v(size), v(metres))));
            t.store(state, add(v(base), i(2)), add(load(param, i(5)), mul(v(out), Expr.MathCall.sin(v(turn)))));
            t.store(state, add(v(base), i(3)), f(RISING));
            for (int k = 4; k < STATE; k++) {
                t.store(state, add(v(base), i(k)), f(0));
            }
            t.store(state, add(v(base), i(RADIUS)), v(size));
        });
        return new Function("bubblesRelease", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /**
     * One invocation a slot: a rising bubble carried by the water and its rise, floating once it reaches the surface; a
     * floating one carried by the water under it, held on the surface, older, and gone at its lifetime; and either gone
     * inside the solid. Bindings: {@code smooth} (0), {@code state} (1), {@code traits} (2), {@code bubbleParams} (3),
     * the grid's velocity {@code gu, gv, gw} (4 to 6), the light's {@code params} with the solid (7).
     */
    static Function move(int nx, int ny, int nz, int cap, int solidFrom, int hasSolid) {
        Buffer smooth = new Buffer("smooth", 0, F32);
        Buffer state = new Buffer("state", 1, F32);
        Buffer traits = new Buffer("traits", 2, F32);
        Buffer param = new Buffer("bubbleParams", 3, F32);
        Buffer[] g = {new Buffer("gu", 4, F32), new Buffer("gv", 5, F32), new Buffer("gw", 6, F32)};
        Buffer light = new Buffer("params", 7, F32);
        Body b = new Body();
        LocalVar s = b.let("s", new Expr.InvocationId());
        b.when(lt(v(s), i(cap)), t -> {
            LocalVar base = t.let("base", mul(v(s), i(STATE)));
            LocalVar kind = t.let("kind", load(state, add(v(base), i(3))));
            t.when(gt(v(kind), f(0.5)), u -> {
                LocalVar dt = u.let("dt", load(param, i(0)));
                LocalVar metres = u.let("metres", load(param, i(1)));
                LocalVar rm = u.let("rm", load(state, add(v(base), i(RADIUS))));
                LocalVar radius = u.let("radius", div(v(rm), v(metres)));
                LocalVar rise = u.let("rise", div(rise(u, "rise", v(rm)), v(metres)));
                LocalVar x = u.let("x", load(state, v(base)));
                LocalVar y = u.let("y", load(state, add(v(base), i(1))));
                LocalVar z = u.let("z", load(state, add(v(base), i(2))));
                LocalVar age = u.let("age", load(state, add(v(base), i(4))));
                LocalVar h = u.let("h", height(u, "h", smooth, v(x), v(z), nx, nz));
                LocalVar floating = u.let("floating", gt(v(kind), f(1.5)));
                // The water where the bubble is, or just under the surface for one floating on it.
                LocalVar at = u.let("at", v(y));
                u.when(v(floating), w -> w.set(at, sub(v(h), f(0.75))));
                Expr[] flow = new Expr[3];
                for (int k = 0; k < 3; k++) {
                    flow[k] = v(u.let("flow" + k, trilinear(u, "g" + k, g[k], v(x), v(at), v(z), nx, ny, nz)));
                }
                u.set(x, add(v(x), mul(flow[0], v(dt))));
                u.set(z, add(v(z), mul(flow[2], v(dt))));
                u.when(not(v(floating)), w -> {
                    w.set(y, add(v(y), mul(add(flow[1], v(rise)), v(dt))));
                    // The solid in the way: the bubble held against it, along its nearest face. Risen into a tilted
                    // underside and put back square to it, what is left of the rise is a slide up the slope, so air
                    // under a box gathers, runs to its high edge and gets out.
                    w.when(gt(load(light, i(hasSolid)), f(0.5)),
                            q -> outOf(q, "out", Caustics.Box.load(q, light, solidFrom), x, y, z, radius));
                    LocalVar reached = w.let("reached", height(w, "reached", smooth, v(x), v(z), nx, nz));
                    w.when(not(lt(v(y), v(reached))), r -> {
                        r.set(kind, f(FLOATING));
                        // Arriving, its cap's film may break at once, the more likely the larger it is.
                        LocalVar arrive = r.let("arrive", sub(f(1), Expr.MathCall.exp(
                                mul(f(-ARRIVE), mul(v(rm), v(rm))))));
                        r.when(and(gt(bitAnd(toInt(load(param, i(3))), i(BURST)), i(0)),
                                lt(hash01(r, "arrival", add(v(s), i(cap)), toInt(load(param, i(2)))), v(arrive))),
                                q -> q.set(kind, f(EMPTY)));
                    });
                });
                walls(u, x, z, radius, nx, nz);
                LocalVar top = u.let("top", height(u, "top", smooth, v(x), v(z), nx, nz));
                u.when(gt(v(kind), f(1.5)), w -> {
                    w.set(y, v(top));
                    w.set(age, add(v(age), v(dt)));
                    // Its film breaks at random, at a rate that goes as its area: a larger cap has more film to fail.
                    w.when(and(gt(bitAnd(toInt(load(param, i(3))), i(BURST)), i(0)),
                            lt(hash01(w, "burst", v(s), toInt(load(param, i(2)))),
                                    div(mul(v(dt), mul(v(rm), v(rm))), f(LIFE * MEDIAN * MEDIAN)))),
                            q -> q.set(kind, f(EMPTY)));
                });
                // Under the floor, or where the solid is: gone.
                u.when(lt(v(y), f(Flip3.WALL)), w -> w.set(kind, f(EMPTY)));
                Caustics.Box box = Caustics.Box.load(u, light, solidFrom);
                u.when(and(gt(load(light, i(hasSolid)), f(0.5)), box.contains(u, "in", v(x), v(y), v(z), 0)),
                        w -> w.set(kind, f(EMPTY)));
                u.store(state, v(base), v(x));
                u.store(state, add(v(base), i(1)), v(y));
                u.store(state, add(v(base), i(2)), v(z));
                u.store(state, add(v(base), i(3)), v(kind));
                u.store(state, add(v(base), i(4)), v(age));
            });
        });
        return new Function("bubblesMove", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /**
     * One invocation a slot: a floating bubble put at the head of its cell's list, a cell a node's column. Each list
     * holds a slot as its index plus one, and ends at zero. Bindings: {@code state} (0), {@code heads} (1), {@code next}
     * (2).
     */
    static Function insert(int nx, int nz, int cap) {
        Buffer state = new Buffer("state", 0, F32);
        Buffer heads = new Buffer("heads", 1, I32);
        Buffer next = new Buffer("next", 2, I32);
        Body b = new Body();
        LocalVar s = b.let("s", new Expr.InvocationId());
        b.when(lt(v(s), i(cap)), t -> {
            LocalVar base = t.let("base", mul(v(s), i(STATE)));
            t.when(gt(load(state, add(v(base), i(3))), f(1.5)), u -> {
                LocalVar cell = u.let("cell", cell(load(state, v(base)), load(state, add(v(base), i(2))), nx, nz));
                LocalVar was = u.fetchAtomic("was", AtomicOp.EXCHANGE, heads, v(cell), add(v(s), i(1)));
                u.store(next, v(s), v(was));
            });
        });
        return new Function("bubblesInsert", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /**
     * One invocation a slot: for a floating bubble, its move from every floating bubble in its cell and the eight
     * around it, written beside its state, so every bubble reads where the others were.
     *
     * <p>Pulling: the capillary pull of each it does not touch, at the speed the water's drag lets it, closing at most
     * half the gap to each, and held to {@link #STRIDE} of its radius in all. The contacts then take what of it they
     * must ({@link #contact}).
     *
     * <p>Separating: every overlap the moves left pushed out, half by each: what the contacts' passes did not quite
     * settle, cleaned up where they are.
     *
     * <p>Bindings: {@code state} (0), {@code heads} (1), {@code next} (2), {@code traits} (3), {@code bubbleParams} (4),
     * the round's {@code contacts} (5): written by the pull, read by the clean-up.
     */
    static Function interact(int nx, int nz, int cap, boolean pulling, int solidFrom, int hasSolid) {
        Buffer state = new Buffer("state", 0, F32);
        Buffer heads = new Buffer("heads", 1, I32);
        Buffer next = new Buffer("next", 2, I32);
        Buffer traits = new Buffer("traits", 3, F32);
        Buffer param = new Buffer("bubbleParams", 4, F32);
        Buffer list = new Buffer("contacts", 5, I32);
        Buffer light = new Buffer("params", 6, F32);
        Body b = new Body();
        LocalVar s = b.let("s", new Expr.InvocationId());
        b.when(lt(v(s), i(cap)), t -> {
            LocalVar base = t.let("base", mul(v(s), i(STATE)));
            t.when(gt(load(state, add(v(base), i(3))), f(1.5)), u -> {
                LocalVar metres = u.let("metres", load(param, i(1)));
                LocalVar dt = u.let("dt", div(load(param, i(0)), f(SUBSTEPS)));
                LocalVar listed = u.let("listed", i(0));
                LocalVar listAt = u.let("listAt", mul(v(s), i(MOST_CONTACTS)));
                LocalVar x = u.let("x", load(state, v(base)));
                LocalVar z = u.let("z", load(state, add(v(base), i(2))));
                LocalVar ri = u.let("ri", load(state, add(v(base), i(RADIUS))));
                LocalVar qi = u.let("qi", meniscus(v(ri)));
                // Metres a second for each newton: a sphere's drag in water, 6πμR.
                LocalVar mobility = u.let("mobility", div(f(1), mul(f(6 * Math.PI * MU), v(ri))));
                LocalVar moveX = u.let("moveX", f(0));
                LocalVar moveZ = u.let("moveZ", f(0));
                Neighbours around = new Neighbours(state, heads, next, traits, s, x, z, metres, nx, nz);
                if (pulling) {
                    around.each(u, "p", (o, n, ddx, ddz, d, rj, other) -> {
                        LocalVar qj = o.let(n + "qj", meniscus(rj));
                        // F = 2πσ q₁q₂ K₁(d/ℓc)/ℓc, with K₁(x) ≈ e^−x √(1 + πx/2) / x.
                        LocalVar kx = o.let(n + "kx", div(d, f(CAPILLARY)));
                        LocalVar k1 = o.let(n + "k1", div(mul(Expr.MathCall.exp(neg(v(kx))),
                                sqrt(add(f(1), mul(f(Math.PI / 2), v(kx))))), v(kx)));
                        LocalVar force = o.let(n + "f", div(mul(mul(f(2 * Math.PI * SIGMA),
                                mul(v(qi), v(qj))), v(k1)), f(CAPILLARY)));
                        LocalVar gap = o.let(n + "gap", sub(d, add(v(ri), rj)));
                        o.when(gt(v(gap), f(0)), p -> {
                            LocalVar step = p.let(n + "step", min(
                                    mul(mul(v(force), v(mobility)), v(dt)), mul(f(0.5), v(gap))));
                            p.set(moveX, add(v(moveX), div(mul(v(step), ddx), d)));
                            p.set(moveZ, add(v(moveZ), div(mul(v(step), ddz), d)));
                        });
                        // Touching, or near enough to touch this round: listed, for the passes after.
                        o.when(and(lt(v(gap), mul(f(NEAR), add(v(ri), rj))), lt(v(listed), i(MOST_CONTACTS))), p -> {
                            p.store(list, add(v(listAt), v(listed)), add(other, i(1)));
                            p.set(listed, add(v(listed), i(1)));
                        });
                    });
                    for (int k = 0; k < MOST_CONTACTS; k++) {
                        final int at = k;
                        u.when(not(lt(i(at), v(listed))), p -> p.store(list, add(v(listAt), i(at)), i(0)));
                    }
                    // The edges: the water rises up the walls and the solid's sides where it wets them, and a bubble
                    // climbs that meniscus as it climbs another bubble's. 2πσ·q·|∇h|, |∇h| = (h₀/ℓc)·e^(−s/ℓc).
                    LocalVar climb = u.let("climb", mul(mul(f(2 * Math.PI * SIGMA * RISE / CAPILLARY), v(qi)),
                            v(mobility)));
                    Edge edge = (name, from, towardX, towardZ) -> {
                        LocalVar gap = u.let(name + "gap", max(sub(from, v(ri)), f(0)));
                        LocalVar step = u.let(name + "step", min(mul(mul(v(climb),
                                Expr.MathCall.exp(div(neg(from), f(CAPILLARY)))), v(dt)), mul(f(0.5), v(gap))));
                        u.set(moveX, add(v(moveX), mul(v(step), towardX)));
                        u.set(moveZ, add(v(moveZ), mul(v(step), towardZ)));
                    };
                    edge.climb("wx0", mul(sub(v(x), f(Flip3.WALL)), v(metres)), f(-1), f(0));
                    edge.climb("wx1", mul(sub(f(nx - 1 - Flip3.WALL), v(x)), v(metres)), f(1), f(0));
                    edge.climb("wz0", mul(sub(v(z), f(Flip3.WALL)), v(metres)), f(0), f(-1));
                    edge.climb("wz1", mul(sub(f(nz - 1 - Flip3.WALL), v(z)), v(metres)), f(0), f(1));
                    u.when(gt(load(light, i(hasSolid)), f(0.5)), w -> {
                        LocalVar y = w.let("y", load(state, add(v(base), i(1))));
                        Side side = Side.of(w, "side", Caustics.Box.load(w, light, solidFrom), v(x), v(y), v(z));
                        LocalVar s2 = w.let("sideS", mul(side.distance(), v(metres)));
                        LocalVar gap = w.let("sideGap", max(sub(v(s2), v(ri)), f(0)));
                        LocalVar step = w.let("sideStep", min(mul(mul(v(climb),
                                Expr.MathCall.exp(div(neg(v(s2)), f(CAPILLARY)))), v(dt)), mul(f(0.5), v(gap))));
                        w.set(moveX, add(v(moveX), mul(v(step), side.towardX())));
                        w.set(moveZ, add(v(moveZ), mul(v(step), side.towardZ())));
                    });
                    LocalVar held = u.let("held", hold(u, "pull", moveX, moveZ, mul(f(STRIDE), v(ri))));
                    u.set(moveX, mul(v(moveX), v(held)));
                    u.set(moveZ, mul(v(moveZ), v(held)));
                } else {
                    new Contacts(state, list, traits, s, x, z, metres).each(u, "s", (o, n, ddx, ddz, d, rj, other) -> {
                        LocalVar gap = o.let(n + "gap", sub(d, add(v(ri), rj)));
                        o.when(lt(v(gap), f(0)), p -> {
                            // What overlap the contacts' passes leave is numerical, and split evenly, which a small
                            // bubble wedged between large ones settles in a pass or two; the physics is theirs.
                            LocalVar share = p.let(n + "share", f(0.5));
                            p.set(moveX, add(v(moveX), div(mul(mul(v(share), v(gap)), ddx), d)));
                            p.set(moveZ, add(v(moveZ), div(mul(mul(v(share), v(gap)), ddz), d)));
                        });
                    });
                    LocalVar held = u.let("held", hold(u, "push", moveX, moveZ, v(ri)));
                    u.set(moveX, mul(v(moveX), v(held)));
                    u.set(moveZ, mul(v(moveZ), v(held)));
                }
                u.store(state, add(v(base), i(5)), div(v(moveX), v(metres)));
                u.store(state, add(v(base), i(6)), div(v(moveZ), v(metres)));
            });
        });
        return new Function(pulling ? "bubblesPull" : "bubblesSeparate", new Type.FunctionType(Type.VOID, List.of()),
                b.finish());
    }

    /**
     * One invocation a slot: one Jacobi pass over a floating bubble's contacts, on the moves the pull gave them, read at
     * {@code from} in each state and written at {@code to}. Two bubbles touching, or nearly, may close by no more than
     * the gap between them; what they would close by past it is a contact force's to cancel, equal and opposite, so each
     * gives way inversely to its drag, this one by {@code rj / (ri + rj)} of it, at {@link #RELAX} so a bubble with
     * many contacts is not overcorrected. So a large bubble pressing on a small one shoves it aside, a clump's forces
     * sum to nothing, and it does not push itself along. Bindings: {@code state} (0), {@code heads} (1), {@code next}
     * (2), {@code traits} (3), {@code bubbleParams} (4), the round's {@code contacts} (5).
     */
    static Function contact(int nx, int nz, int cap, int from, int to) {
        Buffer state = new Buffer("state", 0, F32);
        Buffer heads = new Buffer("heads", 1, I32);
        Buffer next = new Buffer("next", 2, I32);
        Buffer traits = new Buffer("traits", 3, F32);
        Buffer param = new Buffer("bubbleParams", 4, F32);
        Buffer list = new Buffer("contacts", 5, I32);
        Body b = new Body();
        LocalVar s = b.let("s", new Expr.InvocationId());
        b.when(lt(v(s), i(cap)), t -> {
            LocalVar base = t.let("base", mul(v(s), i(STATE)));
            t.when(gt(load(state, add(v(base), i(3))), f(1.5)), u -> {
                LocalVar metres = u.let("metres", load(param, i(1)));
                LocalVar x = u.let("x", load(state, v(base)));
                LocalVar z = u.let("z", load(state, add(v(base), i(2))));
                LocalVar ri = u.let("ri", load(state, add(v(base), i(RADIUS))));
                // This bubble's move and the others', in metres.
                LocalVar mx = u.let("mx", mul(load(state, add(v(base), i(from))), v(metres)));
                LocalVar mz = u.let("mz", mul(load(state, add(v(base), i(from + 1))), v(metres)));
                LocalVar fixX = u.let("fixX", f(0));
                LocalVar fixZ = u.let("fixZ", f(0));
                new Contacts(state, list, traits, s, x, z, metres).each(u, "k",
                        (o, n, ddx, ddz, d, rj, other) -> {
                            LocalVar gap = o.let(n + "gap", sub(d, add(v(ri), rj)));
                            o.when(lt(v(gap), mul(f(TOUCH), add(v(ri), rj))), p -> {
                                LocalVar ob = p.let(n + "mb", mul(other, i(STATE)));
                                LocalVar ux = p.let(n + "ux", div(ddx, d));
                                LocalVar uz = p.let(n + "uz", div(ddz, d));
                                // How much they close by, this toward that, past what the gap allows.
                                LocalVar closing = p.let(n + "closing", sub(add(
                                        mul(sub(v(mx), mul(load(state, add(v(ob), i(from))), v(metres))), v(ux)),
                                        mul(sub(v(mz), mul(load(state, add(v(ob), i(from + 1))), v(metres))), v(uz))),
                                        max(v(gap), f(0))));
                                p.when(gt(v(closing), f(0)), q -> {
                                    LocalVar give = q.let(n + "give",
                                            mul(f(RELAX), mul(v(closing), div(rj, add(v(ri), rj)))));
                                    q.set(fixX, sub(v(fixX), mul(v(give), v(ux))));
                                    q.set(fixZ, sub(v(fixZ), mul(v(give), v(uz))));
                                });
                            });
                        });
                u.store(state, add(v(base), i(to)), div(add(v(mx), v(fixX)), v(metres)));
                u.store(state, add(v(base), i(to + 1)), div(add(v(mz), v(fixZ)), v(metres)));
            });
        });
        return new Function("bubblesContact" + from, new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /**
     * The bubbles a floating bubble touched, or nearly, when its round's pull walked its cells: {@link #MOST_CONTACTS}
     * slots a bubble, each another's slot plus one, zero past the last. What the contacts' and the clean-up's passes read
     * in place of walking the cells again, which in a dense raft is hundreds of bubbles a pass.
     */
    private record Contacts(Buffer state, Buffer list, Buffer traits, LocalVar self, LocalVar x, LocalVar z,
                            LocalVar metres) {

        void each(Body u, String name, Pair pair) {
            for (int k = 0; k < MOST_CONTACTS; k++) {
                String n = name + k;
                LocalVar entry = u.let(n + "e", load(list, add(mul(v(self), i(MOST_CONTACTS)), i(k))));
                u.when(gt(v(entry), i(0)), o -> {
                    LocalVar other = o.let(n + "o", sub(v(entry), i(1)));
                    LocalVar ob = o.let(n + "ob", mul(v(other), i(STATE)));
                    LocalVar ddx = o.let(n + "dx", mul(sub(load(state, v(ob)), v(x)), v(metres)));
                    LocalVar ddz = o.let(n + "dz", mul(sub(load(state, add(v(ob), i(2))), v(z)), v(metres)));
                    LocalVar d = o.let(n + "d", add(sqrt(add(mul(v(ddx), v(ddx)), mul(v(ddz), v(ddz)))), f(1e-7)));
                    LocalVar rj = o.let(n + "rj", load(state, add(v(ob), i(RADIUS))));
                    pair.meet(o, n, v(ddx), v(ddz), v(d), v(rj), v(other));
                });
            }
        }
    }

    /**
     * A bubble inside the solid grown by its radius put out of it the least way: along the box's axis it is least deep
     * on, to a radius outside that face, in the box's frame, then back into the world's. Nothing for one outside.
     */
    private static void outOf(Body b, String name, Caustics.Box box, LocalVar x, LocalVar y, LocalVar z,
                              LocalVar radius) {
        Expr[] r = box.local(b, name + "l", v(x), v(y), v(z));
        Expr[] half = box.half();
        LocalVar[] at = new LocalVar[3];
        LocalVar[] deep = new LocalVar[3];
        for (int a = 0; a < 3; a++) {
            at[a] = b.let(name + "at" + a, r[a]);
            deep[a] = b.let(name + "deep" + a, sub(add(half[a], v(radius)), abs(v(at[a]))));
        }
        Expr inside = and(and(gt(v(deep[0]), f(0)), gt(v(deep[1]), f(0))), gt(v(deep[2]), f(0)));
        b.when(inside, w -> {
            LocalVar first = w.let(name + "first", and(not(gt(v(deep[0]), v(deep[1]))), not(gt(v(deep[0]), v(deep[2])))));
            LocalVar second = w.let(name + "second", and(not(v(first)), not(gt(v(deep[1]), v(deep[2])))));
            LocalVar third = w.let(name + "third", and(not(v(first)), not(v(second))));
            LocalVar[] which = {first, second, third};
            for (int a = 0; a < 3; a++) {
                final int axis = a;
                w.when(v(which[a]), q -> {
                    LocalVar face = q.let(name + "face" + axis, add(half[axis], v(radius)));
                    q.when(lt(v(at[axis]), f(0)), n -> n.set(face, neg(v(face))));
                    q.set(at[axis], v(face));
                });
            }
            Expr[] world = box.toWorld(w, name + "w", v(at[0]), v(at[1]), v(at[2]));
            w.set(x, add(box.cx(), world[0]));
            w.set(y, add(box.cy(), world[1]));
            w.set(z, add(box.cz(), world[2]));
        });
    }

    /** A wall a bubble climbs toward: its name, how far its centre is from the wall, and the way to it. */
    private interface Edge {
        void climb(String name, Expr s, Expr towardX, Expr towardZ);
    }

    /**
     * The solid's side nearest a point: how far, in nodes, from the point to the box's surface (zero inside it), and the
     * way to it across the water, a unit along the surface: the nearest point's offset in the box's frame, turned back
     * into the world's and laid flat.
     */
    record Side(Expr distance, Expr towardX, Expr towardZ) {

        static Side of(Body b, String name, Caustics.Box box, Expr x, Expr y, Expr z) {
            Expr[] r = box.local(b, name + "l", x, y, z);
            Expr[] half = box.half();
            Expr[] out = new Expr[3];
            for (int a = 0; a < 3; a++) {
                out[a] = v(b.let(name + "o" + a, sub(r[a], clamp(r[a], neg(half[a]), half[a]))));
            }
            LocalVar d = b.let(name + "d", sqrt(add(add(mul(out[0], out[0]), mul(out[1], out[1])), mul(out[2], out[2]))));
            LocalVar inv = b.let(name + "inv", div(f(-1), max(v(d), f(1e-6))));
            Expr[] w = box.toWorld(b, name + "w", mul(out[0], v(inv)), mul(out[1], v(inv)), mul(out[2], v(inv)));
            LocalVar flat = b.let(name + "flat", max(sqrt(add(mul(w[0], w[0]), mul(w[2], w[2]))), f(1e-6)));
            return new Side(v(d), v(b.let(name + "tx", div(w[0], v(flat)))), v(b.let(name + "tz", div(w[2], v(flat)))));
        }
    }

    /** What a bubble sees of another near it: the way to it, in metres, how far, its radius, and its slot. */
    private interface Pair {
        void meet(Body o, String name, Expr ddx, Expr ddz, Expr d, Expr rj, Expr other);
    }

    /**
     * The floating bubbles in a bubble's cell and the eight around it, walked by the cells' lists: each but itself
     * handed to a {@link Pair}.
     */
    private record Neighbours(Buffer state, Buffer heads, Buffer next, Buffer traits, LocalVar self, LocalVar x,
                              LocalVar z, LocalVar metres, int nx, int nz) {

        void each(Body u, String name, Pair pair) {
            LocalVar col = u.let(name + "col", floor(clamp(v(x), f(0), f(nx - 1.001))));
            LocalVar row = u.let(name + "row", floor(clamp(v(z), f(0), f(nz - 1.001))));
            for (int dz = -1; dz <= 1; dz++) {
                for (int dx = -1; dx <= 1; dx++) {
                    String n = name + (dx + 1) + (dz + 1);
                    Expr cx = add(v(col), f(dx));
                    Expr cz = add(v(row), f(dz));
                    Expr within = and(and(not(lt(cx, f(0))), lt(cx, f(nx))), and(not(lt(cz, f(0))), lt(cz, f(nz))));
                    u.when(within, w -> {
                        LocalVar j = w.let(n + "j", load(heads, toInt(add(mul(cz, f(nx)), cx))));
                        w.loop(gt(v(j), i(0)), l -> {
                            LocalVar other = l.let(n + "o", sub(v(j), i(1)));
                            LocalVar ob = l.let(n + "ob", mul(v(other), i(STATE)));
                            l.when(not(eq(v(other), v(self))), o -> {
                                LocalVar ddx = o.let(n + "dx", mul(sub(load(state, v(ob)), v(x)), v(metres)));
                                LocalVar ddz = o.let(n + "dz", mul(sub(load(state, add(v(ob), i(2))), v(z)), v(metres)));
                                LocalVar d = o.let(n + "d",
                                        add(sqrt(add(mul(v(ddx), v(ddx)), mul(v(ddz), v(ddz)))), f(1e-7)));
                                LocalVar rj = o.let(n + "rj", load(state, add(v(ob), i(RADIUS))));
                                pair.meet(o, n, v(ddx), v(ddz), v(d), v(rj), v(other));
                            });
                            l.set(j, load(next, v(other)));
                        });
                    });
                }
            }
        }
    }

    /**
     * One invocation a slot: a floating bubble moved by what {@link #interact} worked out, inside the walls, outside the
     * solid, on the surface where it now is. A bubble pressed into the solid's side is put back against it, along the
     * solid's outward normal there, as the walls hold one. Bindings: {@code smooth} (0), {@code state} (1),
     * {@code traits} (2), {@code bubbleParams} (3), the light's {@code params} with the solid (4).
     */
    static Function apply(int nx, int nz, int cap, int solidFrom, int hasSolid) {
        Buffer smooth = new Buffer("smooth", 0, F32);
        Buffer state = new Buffer("state", 1, F32);
        Buffer traits = new Buffer("traits", 2, F32);
        Buffer param = new Buffer("bubbleParams", 3, F32);
        Buffer light = new Buffer("params", 4, F32);
        Body b = new Body();
        LocalVar s = b.let("s", new Expr.InvocationId());
        b.when(lt(v(s), i(cap)), t -> {
            LocalVar base = t.let("base", mul(v(s), i(STATE)));
            t.when(gt(load(state, add(v(base), i(3))), f(1.5)), u -> {
                LocalVar radius = u.let("radius", div(load(state, add(v(base), i(RADIUS))), load(param, i(1))));
                LocalVar x = u.let("x", add(load(state, v(base)), load(state, add(v(base), i(5)))));
                LocalVar z = u.let("z", add(load(state, add(v(base), i(2))), load(state, add(v(base), i(6)))));
                walls(u, x, z, radius, nx, nz);
                LocalVar y = u.let("y", height(u, "h", smooth, v(x), v(z), nx, nz));
                u.when(gt(load(light, i(hasSolid)), f(0.5)), w -> {
                    Side side = Side.of(w, "side", Caustics.Box.load(w, light, solidFrom), v(x), v(y), v(z));
                    // Pressed in, but its centre still outside: put back a radius out along the outward normal.
                    w.when(and(lt(side.distance(), v(radius)), gt(side.distance(), f(1e-4))), p -> {
                        LocalVar out = p.let("out", sub(v(radius), side.distance()));
                        p.set(x, sub(v(x), mul(v(out), side.towardX())));
                        p.set(z, sub(v(z), mul(v(out), side.towardZ())));
                    });
                });
                u.store(state, v(base), v(x));
                u.store(state, add(v(base), i(1)), v(y));
                u.store(state, add(v(base), i(2)), v(z));
            });
        });
        return new Function("bubblesApply", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /**
     * One invocation a slot: where it is shown, after {@code offset} words of {@code shown}: {@code x, y, z} and its
     * radius in nodes, or a radius of zero for an empty slot; and the first, the number of slots. After the slots, the
     * surface's height a column, one invocation a column, from {@code smooth}. Dispatched over the larger of
     * {@code cap} and {@code columns}. Bindings: {@code state} (0), {@code traits} (1), {@code bubbleParams} (2),
     * {@code shown} (3), {@code smooth} (4).
     */
    static Function publish(int cap, int offset, int columns) {
        Buffer state = new Buffer("state", 0, F32);
        Buffer traits = new Buffer("traits", 1, F32);
        Buffer param = new Buffer("bubbleParams", 2, F32);
        Buffer shown = new Buffer("shown", 3, F32);
        Buffer smooth = new Buffer("smooth", 4, F32);
        Body b = new Body();
        LocalVar s = b.let("s", new Expr.InvocationId());
        b.when(lt(v(s), i(columns)), t -> t.store(shown, add(i(offset + heights(cap)), v(s)), load(smooth, v(s))));
        b.when(lt(v(s), i(cap)), t -> {
            t.when(eq(v(s), i(0)), u -> u.store(shown, i(offset), f(cap)));
            LocalVar base = t.let("base", mul(v(s), i(STATE)));
            LocalVar to = t.let("to", add(i(offset + HEADER), mul(v(s), i(SHOWN))));
            LocalVar radius = t.let("radius", f(0));
            t.when(gt(load(state, add(v(base), i(3))), f(0.5)),
                    u -> u.set(radius, div(load(state, add(v(base), i(RADIUS))), load(param, i(1)))));
            // A rising bubble's radius is shown negative: it is under the water, and drawn as seen through it.
            t.when(and(gt(load(state, add(v(base), i(3))), f(0.5)), lt(load(state, add(v(base), i(3))), f(1.5))),
                    u -> u.set(radius, neg(v(radius))));
            for (int k = 0; k < 3; k++) {
                t.store(shown, add(v(to), i(k)), load(state, add(v(base), i(k))));
            }
            t.store(shown, add(v(to), i(3)), v(radius));
        });
        return new Function("bubblesPublish", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /**
     * One invocation a slot: a floating bubble chooses at most one it touches to merge with this step, each pair it
     * touches rolling its own chance, {@code dt / MERGE_TIME}, the same roll from either side. Written to {@code choice}
     * as the other's slot plus one, zero for none. Bindings: {@code state} (0), the last round's {@code contacts} (1),
     * {@code choice} (2), {@code bubbleParams} (3).
     */
    static Function choose(int cap) {
        Buffer state = new Buffer("state", 0, F32);
        Buffer list = new Buffer("contacts", 1, I32);
        Buffer choice = new Buffer("choice", 2, I32);
        Buffer param = new Buffer("bubbleParams", 3, F32);
        Body b = new Body();
        LocalVar s = b.let("s", new Expr.InvocationId());
        b.when(lt(v(s), i(cap)), t -> {
            LocalVar chosen = t.let("chosen", i(0));
            LocalVar base = t.let("base", mul(v(s), i(STATE)));
            t.when(and(gt(load(state, add(v(base), i(3))), f(1.5)),
                    gt(bitAnd(toInt(load(param, i(3))), i(MERGE)), i(0))), u -> {
                LocalVar chance = u.let("chance", div(load(param, i(0)), f(MERGE_TIME)));
                LocalVar run = u.let("run", toInt(load(param, i(2))));
                LocalVar x = u.let("x", load(state, v(base)));
                LocalVar z = u.let("z", load(state, add(v(base), i(2))));
                LocalVar metres = u.let("metres", load(param, i(1)));
                LocalVar ri = u.let("ri", load(state, add(v(base), i(RADIUS))));
                for (int k = 0; k < MOST_CONTACTS; k++) {
                    String n = "m" + k;
                    LocalVar entry = u.let(n + "e", load(list, add(mul(v(s), i(MOST_CONTACTS)), i(k))));
                    u.when(and(gt(v(entry), i(0)), eq(v(chosen), i(0))), o -> {
                        LocalVar other = o.let(n + "o", sub(v(entry), i(1)));
                        LocalVar ob = o.let(n + "ob", mul(v(other), i(STATE)));
                        LocalVar ddx = o.let(n + "dx", mul(sub(load(state, v(ob)), v(x)), v(metres)));
                        LocalVar ddz = o.let(n + "dz", mul(sub(load(state, add(v(ob), i(2))), v(z)), v(metres)));
                        LocalVar d = o.let(n + "d", sqrt(add(mul(v(ddx), v(ddx)), mul(v(ddz), v(ddz)))));
                        LocalVar reach = o.let(n + "reach", add(v(ri), load(state, add(v(ob), i(RADIUS)))));
                        Expr touching = lt(sub(v(d), v(reach)), mul(f(TOUCH), v(reach)));
                        Expr floating = gt(load(state, add(v(ob), i(3))), f(1.5));
                        o.when(and(touching, floating), p -> {
                            // The pair's own roll: its sum and product are the same whichever of the two asks.
                            LocalVar roll = p.let(n + "roll", hash01(p, n + "roll", add(v(s), v(other)),
                                    add(mul(v(s), v(other)), mul(v(run), i(7919)))));
                            p.when(lt(v(roll), v(chance)), q -> q.set(chosen, v(entry)));
                        });
                    });
                }
            });
            t.store(choice, v(s), v(chosen));
        });
        return new Function("bubblesChoose", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /**
     * One invocation a slot: where two bubbles chose each other ({@link #choose}), they are one. The larger takes the
     * smaller in, its radius {@code ∛(r₁³ + r₂³)}, the air of both, its centre where their air's was; the smaller is gone.
     * Each of the two writes only itself, so neither reads what the other writes. Bindings: {@code state} (0),
     * {@code choice} (1).
     */
    static Function merge(int cap) {
        Buffer state = new Buffer("state", 0, F32);
        Buffer choice = new Buffer("choice", 1, I32);
        Body b = new Body();
        LocalVar s = b.let("s", new Expr.InvocationId());
        b.when(lt(v(s), i(cap)), t -> {
            LocalVar chose = t.let("chose", load(choice, v(s)));
            t.when(gt(v(chose), i(0)), u -> {
                LocalVar other = u.let("other", sub(v(chose), i(1)));
                u.when(eq(load(choice, v(other)), add(v(s), i(1))), w -> {
                    LocalVar base = w.let("base", mul(v(s), i(STATE)));
                    LocalVar ob = w.let("ob", mul(v(other), i(STATE)));
                    LocalVar ri = w.let("ri", load(state, add(v(base), i(RADIUS))));
                    LocalVar rj = w.let("rj", load(state, add(v(ob), i(RADIUS))));
                    // The larger takes the smaller in; of two the same, the lower slot.
                    Expr taker = or(gt(v(ri), v(rj)), and(not(gt(v(rj), v(ri))), lt(v(s), v(other))));
                    LocalVar vi = w.let("vi", mul(mul(v(ri), v(ri)), v(ri)));
                    LocalVar vj = w.let("vj", mul(mul(v(rj), v(rj)), v(rj)));
                    LocalVar both = w.let("both", add(v(vi), v(vj)));
                    w.when(taker, p -> {
                        for (int k : new int[] {0, 2}) {
                            p.store(state, add(v(base), i(k)), div(add(mul(load(state, add(v(base), i(k))), v(vi)),
                                    mul(load(state, add(v(ob), i(k))), v(vj))), v(both)));
                        }
                        p.store(state, add(v(base), i(RADIUS)),
                                Expr.MathCall.pow(v(both), f(1.0 / 3)));
                    });
                    w.when(not(taker), p -> p.store(state, add(v(base), i(3)), f(EMPTY)));
                });
            });
        });
        return new Function("bubblesMerge", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    /** One invocation a word: {@code state} (0) emptied, every slot with it. */
    static Function empty(int words) {
        Buffer state = new Buffer("state", 0, F32);
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(lt(v(c), i(words)), t -> t.store(state, v(c), f(0)));
        return new Function("bubblesEmpty", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }

    // --- pieces ------------------------------------------------------------------------------------------------------

    /** The surface's height at {@code (x, z)}, in nodes: the smoothed columns' heights, bilinear. */
    private static Expr height(Body b, String name, Buffer smooth, Expr x, Expr z, int nx, int nz) {
        LocalVar cx = b.let(name + "cx", clamp(x, f(0), f(nx - 1.001)));
        LocalVar cz = b.let(name + "cz", clamp(z, f(0), f(nz - 1.001)));
        LocalVar x0 = b.let(name + "x0", floor(v(cx)));
        LocalVar z0 = b.let(name + "z0", floor(v(cz)));
        LocalVar tx = b.let(name + "tx", sub(v(cx), v(x0)));
        LocalVar tz = b.let(name + "tz", sub(v(cz), v(z0)));
        Expr[][] h = new Expr[2][2];
        for (int a = 0; a < 2; a++) {
            for (int d = 0; d < 2; d++) {
                h[a][d] = load(smooth, toInt(add(mul(add(v(z0), f(d)), f(nx)), add(v(x0), f(a)))));
            }
        }
        return mix(mix(h[0][0], h[1][0], v(tx)), mix(h[0][1], h[1][1], v(tx)), v(tz));
    }

    /** A node field at {@code (x, y, z)}, trilinear, the point held inside the grid. */
    private static Expr trilinear(Body b, String name, Buffer grid, Expr x, Expr y, Expr z, int nx, int ny, int nz) {
        LocalVar cx = b.let(name + "cx", clamp(x, f(0), f(nx - 1.001)));
        LocalVar cy = b.let(name + "cy", clamp(y, f(0), f(ny - 1.001)));
        LocalVar cz = b.let(name + "cz", clamp(z, f(0), f(nz - 1.001)));
        LocalVar x0 = b.let(name + "x0", floor(v(cx)));
        LocalVar y0 = b.let(name + "y0", floor(v(cy)));
        LocalVar z0 = b.let(name + "z0", floor(v(cz)));
        LocalVar tx = b.let(name + "tx", sub(v(cx), v(x0)));
        LocalVar ty = b.let(name + "ty", sub(v(cy), v(y0)));
        LocalVar tz = b.let(name + "tz", sub(v(cz), v(z0)));
        Expr[][][] node = new Expr[2][2][2];
        for (int a = 0; a < 2; a++) {
            for (int d = 0; d < 2; d++) {
                for (int e = 0; e < 2; e++) {
                    Expr at = add(mul(add(mul(add(v(z0), f(e)), f(ny)), add(v(y0), f(d))), f(nx)), add(v(x0), f(a)));
                    node[a][d][e] = load(grid, toInt(at));
                }
            }
        }
        return mix(
                mix(mix(node[0][0][0], node[1][0][0], v(tx)), mix(node[0][1][0], node[1][1][0], v(tx)), v(ty)),
                mix(mix(node[0][0][1], node[1][0][1], v(tx)), mix(node[0][1][1], node[1][1][1], v(tx)), v(ty)),
                v(tz));
    }

    /** The cell, a node's column, that {@code (x, z)} is in: held inside the grid. */
    private static Expr cell(Expr x, Expr z, int nx, int nz) {
        Expr col = floor(clamp(x, f(0), f(nx - 1.001)));
        Expr row = floor(clamp(z, f(0), f(nz - 1.001)));
        return toInt(add(mul(row, f(nx)), col));
    }

    /** {@code (x, z)} held a radius in from the pool's walls. */
    private static void walls(Body b, LocalVar x, LocalVar z, LocalVar radius, int nx, int nz) {
        b.set(x, clamp(v(x), add(f(Flip3.WALL), v(radius)), sub(f(nx - 1 - Flip3.WALL), v(radius))));
        b.set(z, clamp(v(z), add(f(Flip3.WALL), v(radius)), sub(f(nz - 1 - Flip3.WALL), v(radius))));
    }

    /** The factor that holds the move {@code (x, z)} to at most {@code most}: 1 when it is within it already. */
    private static Expr hold(Body b, String name, LocalVar x, LocalVar z, Expr most) {
        LocalVar length = b.let(name + "len", sqrt(add(mul(v(x), v(x)), mul(v(z), v(z)))));
        return min(f(1), div(most, max(v(length), f(1e-12))));
    }

    /** A number in {@code [0, 1)} from two integers, by an integer hash: a roll of the dice the same each time. */
    static Expr hash01(Body b, String name, Expr a, Expr c) {
        LocalVar h = b.let(name + "h", add(add(mul(a, i(1664525)), mul(c, i(1013904223))), i(12345)));
        for (int round = 0; round < 3; round++) {
            b.set(h, bitXor(v(h), bitAnd(shiftRight(v(h), i(16)), i(0xffff))));
            if (round < 2) {
                b.set(h, mul(v(h), i(0x45d9f3b)));
            }
        }
        return div(toFloat(bitAnd(v(h), i(0xffffff))), f(16777216));
    }

    private static Expr bitAnd(Expr a, Expr b) {
        return new Expr.Binary(BinaryOp.BIT_AND, a, b);
    }

    private static Expr bitXor(Expr a, Expr b) {
        return new Expr.Binary(BinaryOp.BIT_XOR, a, b);
    }

    private static Expr shiftRight(Expr a, Expr b) {
        return new Expr.Binary(BinaryOp.SHIFT_RIGHT, a, b);
    }
}
