package dev.vexelray.sim.fluid.particle;

import dev.supirvast.vastir.build.Body;
import dev.supirvast.vastir.core.AtomicOp;
import dev.supirvast.vastir.core.Buffer;
import dev.supirvast.vastir.core.Expr;
import dev.supirvast.vastir.core.Function;
import dev.supirvast.vastir.core.LocalVar;
import dev.supirvast.vastir.type.Type;
import dev.vexelray.sim.core.coupling.Load;
import dev.vexelray.sim.core.coupling.Solid;

import java.util.ArrayList;
import java.util.List;

import static dev.supirvast.vastir.build.Body.F32;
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
 * {@link Flip}'s step in three dimensions: MLS-MPM with APIC transfers, a weakly compressible fluid in a walled box,
 * gravity along {@code −y}. It is the same scheme, and the same three passes around the scatter; what changes is the
 * stencil, which is {@code 3×3×3} nodes, and the affine velocity {@code C}, which is {@code 3×3}.
 *
 * <p>For the quadratic B-spline the moment matrix is {@code ¼·I} in any number of dimensions, so {@code C = 4·Σ w·vᵢ ⊗
 * (xᵢ − xₚ)} and the weight gradient is {@code 4·w·(xᵢ − xₚ)} exactly as in two, and the pressure's impulse on a
 * node is the same {@code 4·dt·V₀·B·(1 − J)·w·d}. The wall is the ring of nodes one in from the edge on every face.
 *
 * <p><b>The scatter is direct.</b> A particle adds to 27 nodes in four fields, 108 atomic adds, where the 2D step sums
 * runs of particles in a cell across a subgroup first. That scan carries every amount through five rounds of shuffles
 * and holds them all in registers, and at 108 amounts a lane that is more than a kernel can carry; so this first step
 * takes the collisions and pays the atomics. Their order costs speed and not correctness: particles stirred out of order
 * scatter each warp over the grid, and a step slows (by a fifth over 24,000 steps of still water at 40³), so a step can
 * sort them by cell every so often ({@link #sortCount}, {@link Flip3Step#sort}). A scatter that uses the order is for
 * when the atomics are measured and too slow.
 *
 * <p>Units as {@link Flip}: lengths in node spacings, velocities in node spacings per second, mass so that rest
 * density is {@code ρ₀} per node.
 */
public final class Flip3 {

    /** {@code [dt, gx, gy, gz, bulk, rho0, sigma, cohesion]}, see {@link #params}. */
    public static final int PARAM_COUNT = 8;

    static final int DT = 0;
    static final int GX = 1;
    static final int GY = 2;
    static final int GZ = 3;
    static final int BULK = 4;
    static final int RHO0 = 5;
    static final int SIGMA = 6;
    static final int COHESION = 7;

    /** Particles are kept this far inside the box, as in {@link Flip#WALL}. */
    public static final float WALL = Flip.WALL;
    private static final int WALL_NODE = 1;

    /** Below this mass a node is empty: its velocity is zero. */
    public static final float EMPTY = 1e-9f;

    /** {@code J} is kept within this factor of rest either way: a guard against a step gone wrong, not physics. */
    private static final float J_BOUND = 10;

    private Flip3() {
    }

    /**
     * The parameters as {@code PARAMS} words.
     *
     * @param dt   the step, in seconds
     * @param gx   gravity along x, in node spacings per second squared
     * @param gy   gravity along y, likewise; negative is down
     * @param gz   gravity along z
     * @param bulk the stiffness {@code B}, which with {@code rho0} sets the sound speed {@code √(B/ρ₀)}
     * @param rho0 the rest density, in mass per node
     */
    public static int[] params(double dt, double gx, double gy, double gz, double bulk, double rho0) {
        return params(dt, gx, gy, gz, bulk, rho0, 0);
    }

    /**
     * As above, with surface tension {@code sigma}: a force per length, in rest density times node spacings cubed per
     * second squared, which a step built with tension turns into a force at the interface. Zero is none.
     */
    public static int[] params(double dt, double gx, double gy, double gz, double bulk, double rho0, double sigma) {
        return params(dt, gx, gy, gz, bulk, rho0, sigma, 1);
    }

    /**
     * As above, with {@code cohesion}: the share of the pressure's pull a stretched particle ({@code J > 1}) keeps, from
     * 0 to 1. At 1, as the other overloads have it, a stretched particle pulls on its neighbours as hard as a squeezed
     * one pushes ({@code J·p = B·(1 − J)} either way, as in {@code mpm88}), which holds the water together where it
     * would part, as a strong surface tension would: a splash comes away in sheets and gobs, not drops. Below 1 the
     * water parts more freely; squeezed, it pushes back as hard as ever.
     */
    public static int[] params(double dt, double gx, double gy, double gz, double bulk, double rho0, double sigma,
                               double cohesion) {
        if (!(dt > 0) || !(bulk >= 0) || !(rho0 > 0) || !(cohesion >= 0 && cohesion <= 1)) {
            throw new IllegalArgumentException("dt > 0, bulk >= 0, rho0 > 0 and cohesion in [0, 1], got dt " + dt
                    + ", bulk " + bulk + ", rho0 " + rho0 + ", cohesion " + cohesion);
        }
        return new int[] {bits(dt), bits(gx), bits(gy), bits(gz), bits(bulk), bits(rho0), bits(sigma), bits(cohesion)};
    }

    /** The largest stable step for sound speed {@code √(bulk/rho0)} and flow up to {@code speed}, as {@link Flip#stableStep}. */
    public static double stableStep(double bulk, double rho0, double speed, double courant) {
        return Flip.stableStep(bulk, rho0, speed, courant);
    }

    // --- the buffers a kernel binds, in order ---------------------------------------------------------------

    private static final String[] AFFINE = {"c00", "c01", "c02", "c10", "c11", "c12", "c20", "c21", "c22"};

    /** The particle's names for each field, in the order {@link Flip3Step} holds them. */
    static final String[] PARTICLE = names("x", "y", "z", "u", "v", "w", "m", "j", AFFINE);

    /** The strings and string arrays given, flattened into one array, in order. */
    private static String[] names(Object... parts) {
        List<String> out = new ArrayList<>();
        for (Object part : parts) {
            if (part instanceof String[] many) {
                out.addAll(List.of(many));
            } else {
                out.add((String) part);
            }
        }
        return out.toArray(new String[0]);
    }

    private static List<Buffer> bind(String... names) {
        List<Buffer> buffers = new ArrayList<>();
        for (int k = 0; k < names.length; k++) {
            buffers.add(new Buffer(names[k], k, F32));
        }
        return buffers;
    }

    /** Names the passes bind, which {@link Flip3Step} maps to its buffers. */
    static final String[] CLEAR_NAMES = {"gm", "gmu", "gmv", "gmw"};
    static final String[] SCATTER_NAMES = names("gm", "gmu", "gmv", "gmw", PARTICLE, "params");
    static final String[] GRID_NAMES = {"gm", "gmu", "gmv", "gmw", "params", "gu", "gv", "gw"};
    static final String[] ADVECT_NAMES = names(PARTICLE, "gu", "gv", "gw", "params");
    /** {@link #GRID_NAMES}, then the capillary stress {@link Tension3#stress} left and the colour it was taken from. */
    static final String[] TENSION_GRID_NAMES = names(GRID_NAMES, Tension3.STRESS_NAMES, "colour");

    /** {@link #SCATTER_NAMES} and {@link #ADVECT_NAMES}, then the particle's {@link Plastic3} stress. */
    static final String[] PLASTIC_SCATTER_NAMES = names(SCATTER_NAMES, Plastic3.STRESS_NAMES, Plastic3.KIND,
            Plastic3.TABLE);
    static final String[] PLASTIC_ADVECT_NAMES = names(ADVECT_NAMES, Plastic3.STRESS_NAMES, Plastic3.KIND,
            Plastic3.TABLE);

    public static final List<Buffer> CLEAR_BUFFERS = bind(CLEAR_NAMES);
    public static final List<Buffer> SCATTER_BUFFERS = bind(SCATTER_NAMES);
    public static final List<Buffer> GRID_BUFFERS = bind(GRID_NAMES);
    public static final List<Buffer> ADVECT_BUFFERS = bind(ADVECT_NAMES);
    public static final List<Buffer> PLASTIC_SCATTER_BUFFERS = bind(PLASTIC_SCATTER_NAMES);
    public static final List<Buffer> PLASTIC_ADVECT_BUFFERS = bind(PLASTIC_ADVECT_NAMES);
    public static final List<Buffer> TENSION_GRID_BUFFERS = bind(TENSION_GRID_NAMES);

    // --- clear ---------------------------------------------------------------------------------------------

    /** One invocation per node: the four fields the scatter accumulates into, to zero. */
    public static Function clear(int nx, int ny, int nz) {
        Body b = new Body();
        LocalVar node = b.let("node", new Expr.InvocationId());
        b.when(lt(v(node), i(nx * ny * nz)), t -> {
            for (Buffer grid : CLEAR_BUFFERS) {
                t.store(grid, v(node), f(0));
            }
        });
        return function("flip3Clear", b);
    }

    // --- scatter -------------------------------------------------------------------------------------------

    /**
     * One invocation per particle: mass, momentum with the affine velocity, and the pressure's impulse, onto its
     * 27 nodes by atomic adds. Node {@code k} at {@code d = xᵢ − xₚ} gets mass {@code w·m} and momentum
     * {@code (w·m)·(v + C·d) + w·s·d} with {@code s = 4·dt·V₀·B·(1 − J)}.
     */
    public static Function scatter(int nx, int ny, int nz) {
        return scatter(nx, ny, nz, false);
    }

    /**
     * {@link #scatter}, and with the impulse of each particle's {@link Plastic3} stress beside the pressure's: node
     * {@code k} gets {@code w·A·d} more, with {@code A = −4·dt·V₀·J·σ}.
     */
    public static Function plasticScatter(int nx, int ny, int nz) {
        return scatter(nx, ny, nz, true);
    }

    private static Function scatter(int nx, int ny, int nz, boolean plastic) {
        Body b = new Body();
        List<Buffer> bs = plastic ? PLASTIC_SCATTER_BUFFERS : SCATTER_BUFFERS;
        Buffer[] grid = {bs.get(0), bs.get(1), bs.get(2), bs.get(3)};
        Buffer[] at = {bs.get(4), bs.get(5), bs.get(6)};
        Buffer[] velocity = {bs.get(7), bs.get(8), bs.get(9)};
        Buffer mass = bs.get(10);
        Buffer volume = bs.get(11);
        List<Buffer> affine = bs.subList(12, 21);
        Buffer params = bs.get(21);

        LocalVar p = b.let("p", new Expr.InvocationId());
        b.when(lt(v(p), new Expr.InvocationCount()), live -> live.when(gt(load(mass, v(p)), f(0)), t -> {
            Stencil3 stencil = Stencil3.of(t, v(p), nx, ny, nz, at[0], at[1], at[2]);
            LocalVar m = t.let("m", load(mass, v(p)));
            LocalVar[] vel = new LocalVar[3];
            for (int a = 0; a < 3; a++) {
                vel[a] = t.let("vel", load(velocity[a], v(p)));
            }
            LocalVar[] c = new LocalVar[9];
            for (int a = 0; a < 9; a++) {
                c[a] = t.let("c", load(affine.get(a), v(p)));
            }
            // 4 · dt · V₀ · J · p, with V₀ = m/ρ₀ and J·p = B·(1 − J) squeezed, and the cohesion's share of it stretched.
            LocalVar give = t.let("give", sub(f(1), load(volume, v(p))));
            LocalVar held = t.let("held", add(max(v(give), f(0)),
                    mul(load(params, i(COHESION)), min(v(give), f(0)))));
            LocalVar s = t.let("s", mul(mul(f(4), mul(load(params, i(DT)), div(v(m), load(params, i(RHO0))))),
                    mul(load(params, i(BULK)), v(held))));
            LocalVar[] stress = null;
            if (plastic) {
                LocalVar current = t.let("vol", mul(div(v(m), load(params, i(RHO0))), load(volume, v(p))));
                stress = Plastic3.impulse(t, v(p), bs.subList(22, 28).toArray(new Buffer[0]), c, current, params,
                        bs.get(28), bs.get(29));
            }
            for (int k = 0; k < 27; k++) {
                LocalVar wgt = stencil.weight(t, k);
                LocalVar[] d = {stencil.dx(t, k), stencil.dy(t, k), stencil.dz(t, k)};
                LocalVar wm = t.let("wm", mul(v(wgt), v(m)));
                LocalVar node = t.let("node", add(v(stencil.base()), i(stencil.offset(k, nx, ny))));
                t.atomic(AtomicOp.ADD, grid[0], v(node), v(wm));
                for (int a = 0; a < 3; a++) {
                    // The node's mass times the velocity there, plus the impulse, which carries the weight too.
                    Expr at3 = add(v(vel[a]), add(mul(v(c[3 * a]), v(d[0])),
                            add(mul(v(c[3 * a + 1]), v(d[1])), mul(v(c[3 * a + 2]), v(d[2])))));
                    Expr push = mul(v(s), v(d[a]));
                    if (plastic) {
                        push = add(push, add(mul(v(stress[3 * a]), v(d[0])),
                                add(mul(v(stress[3 * a + 1]), v(d[1])), mul(v(stress[3 * a + 2]), v(d[2])))));
                    }
                    Expr momentum = add(mul(v(wm), at3), mul(v(wgt), push));
                    t.atomic(AtomicOp.ADD, grid[1 + a], v(node), momentum);
                }
            }
        }));
        return function(plastic ? "flip3PlasticScatter" : "flip3Scatter", b);
    }

    // --- grid ----------------------------------------------------------------------------------------------

    /**
     * One invocation per node: the velocity after the step, which is the scatter's momentum over its mass plus a step
     * of gravity. An empty node has none. On the wall ring of each face the velocity into the wall is dropped.
     */
    public static Function grid(int nx, int ny, int nz) {
        return grid(nx, ny, nz, false);
    }

    /**
     * {@link #grid}, with the surface tension's force added to each node's velocity: {@code dt·σ·F} over its mass, where
     * {@code F} is {@link Tension3#force}'s flux of the capillary stress across the node's faces, over at least
     * {@link Tension#MASS_FLOOR} of a rest mass. The force sums to zero over the grid, and it is zero if {@code σ} is.
     */
    public static Function gridWithTension(int nx, int ny, int nz) {
        return grid(nx, ny, nz, true);
    }

    /**
     * {@link #grid}, or {@link #gridWithTension}, with a {@link Solid} in the fluid: a node the solid's box covers takes
     * the velocity of the solid's material there, keeping what it had moving out, and a wet node just outside loses what
     * it had moving in ({@link #solidNode}), so the fluid cannot enter it, and what it overtook leaves it. A wet node adds
     * the momentum it gives up to {@code gix, giy, giz}, {@code m·(v − v')}: the impulse the fluid gave the solid
     * there. Those accumulate over steps until whoever reads them sets them to zero ({@link #solidLoad}). The solid is
     * {@link #SOLID_WORDS} words in node units ({@link #solid}); one with no extent covers nothing.
     */
    public static Function gridWithSolid(int nx, int ny, int nz, boolean tension) {
        return grid(nx, ny, nz, tension, true);
    }

    private static Function grid(int nx, int ny, int nz, boolean tension) {
        return grid(nx, ny, nz, tension, false);
    }

    private static Function grid(int nx, int ny, int nz, boolean tension, boolean solid) {
        Body b = new Body();
        List<Buffer> bs = solid ? (tension ? TENSION_SOLID_GRID_BUFFERS : SOLID_GRID_BUFFERS)
                : tension ? TENSION_GRID_BUFFERS : GRID_BUFFERS;
        Buffer m = bs.get(0);
        Buffer[] momentum = {bs.get(1), bs.get(2), bs.get(3)};
        Buffer params = bs.get(4);
        Buffer[] out = {bs.get(5), bs.get(6), bs.get(7)};
        int[] size = {nx, ny, nz};
        int[] gravity = {GX, GY, GZ};

        LocalVar node = b.let("node", new Expr.InvocationId());
        b.when(lt(v(node), i(nx * ny * nz)), t -> {
            LocalVar[] at = {
                t.let("ni", mod(v(node), i(nx))),
                t.let("nj", mod(div(v(node), i(nx)), i(ny))),
                t.let("nk", div(v(node), i(nx * ny)))};
            LocalVar mass = t.let("mass", load(m, v(node)));
            LocalVar[] vel = {t.let("uu", f(0)), t.let("vv", f(0)), t.let("ww", f(0))};
            t.when(gt(v(mass), f(EMPTY)), wet -> {
                LocalVar dt = wet.let("dt", load(params, i(DT)));
                for (int a = 0; a < 3; a++) {
                    wet.set(vel[a], add(div(load(momentum[a], v(node)), v(mass)),
                            mul(v(dt), load(params, i(gravity[a])))));
                }
                if (tension) {
                    Buffer[] stress = bs.subList(8, 14).toArray(new Buffer[0]);
                    LocalVar[] force = Tension3.force(wet, nx, ny, nz, bs.get(14), stress, at);
                    // dt · σ · F / max(m, floor · ρ₀)
                    LocalVar push = wet.let("push", div(mul(v(dt), load(params, i(SIGMA))),
                            max(v(mass), mul(f(Tension.MASS_FLOOR), load(params, i(RHO0))))));
                    for (int a = 0; a < 3; a++) {
                        wet.set(vel[a], add(v(vel[a]), mul(v(push), v(force[a]))));
                    }
                }
            });
            if (solid) {
                int first = tension ? TENSION_GRID_NAMES.length : GRID_NAMES.length;
                solidNode(t, bs.get(first), new Buffer[] {bs.get(first + 1), bs.get(first + 2), bs.get(first + 3)},
                        node, at, mass, vel);
            }
            for (int a = 0; a < 3; a++) {
                int axis = a;
                t.when(not(gt(v(at[axis]), i(WALL_NODE))), wall -> wall.set(vel[axis], max(v(vel[axis]), f(0))));
                t.when(gt(v(at[axis]), i(size[axis] - 2 - WALL_NODE)),
                        wall -> wall.set(vel[axis], min(v(vel[axis]), f(0))));
                t.store(out[axis], v(node), v(vel[axis]));
            }
        });
        return function(tension ? "flip3GridWithTension" : "flip3Grid", b);
    }

    // --- a solid ------------------------------------------------------------------------------------------

    /** The words a {@link Solid} takes in the {@code solid} buffer: centre, orientation, half extents, velocity, spin. */
    public static final int SOLID_WORDS = 16;
    /** The buffers the grid adds with a solid: the solid, then the impulse it has taken at each node, by axis. */
    public static final String[] SOLID_NAMES = {"solid", "gix", "giy", "giz"};

    static final String[] SOLID_GRID_NAMES = names(GRID_NAMES, SOLID_NAMES);
    static final String[] TENSION_SOLID_GRID_NAMES = names(TENSION_GRID_NAMES, SOLID_NAMES);
    public static final List<Buffer> SOLID_GRID_BUFFERS = bind(SOLID_GRID_NAMES);
    public static final List<Buffer> TENSION_SOLID_GRID_BUFFERS = bind(TENSION_SOLID_GRID_NAMES);

    /**
     * How far outside the solid's surface, in node spacings, a wet node still may not move toward it. A node is inside
     * where its centre is, so the solid as the nodes see it stops up to a node short of its true surface; the band puts
     * the wall the water meets back near that surface.
     */
    static final float BAND = 0.5f;

    /**
     * The node at {@code at}, against the solid. Its offset {@code r} from the centre is {@code Rᵀr} in the solid's own
     * frame, with {@code R} the matrix of its orientation. Against the solid's material there, {@code u + ω × r}:
     * <ul>
     * <li>a node inside takes the material's velocity, except that wet, it keeps what it had moving out through the
     *     nearest face, so water the solid overtook leaves it again under its own pressure instead of riding inside;</li>
     * <li>a wet node outside within {@link #BAND} of the surface loses only what it had moving toward it, along the
     *     surface's normal there: water meets a wall it cannot enter, and slides along it and leaves it freely.</li>
     * </ul>
     * A wet node adds the momentum it gave up to the impulse.
     */
    private static void solidNode(Body t, Buffer solid, Buffer[] impulse, LocalVar node, LocalVar[] at, LocalVar mass,
                                  LocalVar[] vel) {
        LocalVar qx = t.let("sqx", load(solid, i(3)));
        LocalVar qy = t.let("sqy", load(solid, i(4)));
        LocalVar qz = t.let("sqz", load(solid, i(5)));
        LocalVar qw = t.let("sqw", load(solid, i(6)));
        LocalVar[] rot = {
            t.let("sR", sub(f(1), mul(f(2), add(mul(v(qy), v(qy)), mul(v(qz), v(qz)))))),
            t.let("sR", mul(f(2), sub(mul(v(qx), v(qy)), mul(v(qw), v(qz))))),
            t.let("sR", mul(f(2), add(mul(v(qx), v(qz)), mul(v(qw), v(qy))))),
            t.let("sR", mul(f(2), add(mul(v(qx), v(qy)), mul(v(qw), v(qz))))),
            t.let("sR", sub(f(1), mul(f(2), add(mul(v(qx), v(qx)), mul(v(qz), v(qz)))))),
            t.let("sR", mul(f(2), sub(mul(v(qy), v(qz)), mul(v(qw), v(qx))))),
            t.let("sR", mul(f(2), sub(mul(v(qx), v(qz)), mul(v(qw), v(qy))))),
            t.let("sR", mul(f(2), add(mul(v(qy), v(qz)), mul(v(qw), v(qx))))),
            t.let("sR", sub(f(1), mul(f(2), add(mul(v(qx), v(qx)), mul(v(qy), v(qy))))))};
        LocalVar[] r = new LocalVar[3];
        for (int a = 0; a < 3; a++) {
            r[a] = t.let("sr", sub(toFloat(v(at[a])), load(solid, i(a))));
        }
        LocalVar[] local = new LocalVar[3];
        LocalVar[] half = new LocalVar[3];
        LocalVar[] off = new LocalVar[3];
        Expr inside = null;
        for (int a = 0; a < 3; a++) {
            local[a] = t.let("sl", add(mul(v(rot[a]), v(r[0])), add(mul(v(rot[3 + a]), v(r[1])),
                    mul(v(rot[6 + a]), v(r[2])))));
            half[a] = t.let("sh", load(solid, i(7 + a)));
            // From the nearest point of the solid, in its own frame: zero inside.
            off[a] = t.let("sd", sub(v(local[a]), clamp(v(local[a]), neg(v(half[a])), v(half[a]))));
            Expr within = lt(abs(v(local[a])), v(half[a]));
            inside = inside == null ? within : and(inside, within);
        }
        LocalVar away = t.let("saway", sqrt(add(mul(v(off[0]), v(off[0])), add(mul(v(off[1]), v(off[1])),
                mul(v(off[2]), v(off[2]))))));
        LocalVar isIn = t.let("sin", f(0));
        t.when(inside, in -> in.set(isIn, f(1)));
        LocalVar wet = t.let("swet", f(0));
        t.when(gt(v(mass), f(EMPTY)), w -> w.set(wet, f(1)));
        Expr band = and(not(gt(v(isIn), f(0))), and(gt(v(wet), f(0)), and(gt(v(away), f(0)), lt(v(away), f(BAND)))));
        t.when(or(gt(v(isIn), f(0)), band), near -> {
            // The outward normal in the solid's frame: from the nearest point outside, through the nearest face inside.
            LocalVar[] normal = new LocalVar[3];
            for (int a = 0; a < 3; a++) {
                normal[a] = near.let("sn", div(v(off[a]), max(v(away), f(EMPTY))));
            }
            near.when(gt(v(isIn), f(0)), in -> {
                LocalVar best = in.let("sb", f(Float.MAX_VALUE));
                for (int a = 0; a < 3; a++) {
                    for (int s = -1; s <= 1; s += 2) {
                        int axis = a;
                        float sign = s;
                        LocalVar depth = in.let("sk", sub(v(half[a]), mul(f(sign), v(local[a]))));
                        in.when(lt(v(depth), v(best)), face -> {
                            face.set(best, v(depth));
                            for (int e = 0; e < 3; e++) {
                                face.set(normal[e], f(e == axis ? sign : 0));
                            }
                        });
                    }
                }
            });
            LocalVar[] n = new LocalVar[3];
            for (int e = 0; e < 3; e++) {
                n[e] = near.let("snw", add(mul(v(rot[3 * e]), v(normal[0])), add(mul(v(rot[3 * e + 1]), v(normal[1])),
                        mul(v(rot[3 * e + 2]), v(normal[2])))));
            }
            // The material's velocity there: u + ω × r, in node units a second.
            LocalVar[] omega = {near.let("so", load(solid, i(13))), near.let("so", load(solid, i(14))),
                    near.let("so", load(solid, i(15)))};
            LocalVar[] moving = {
                near.let("sv", add(load(solid, i(10)), sub(mul(v(omega[1]), v(r[2])), mul(v(omega[2]), v(r[1]))))),
                near.let("sv", add(load(solid, i(11)), sub(mul(v(omega[2]), v(r[0])), mul(v(omega[0]), v(r[2]))))),
                near.let("sv", add(load(solid, i(12)), sub(mul(v(omega[0]), v(r[1])), mul(v(omega[1]), v(r[0])))))};
            Expr along = null;
            for (int e = 0; e < 3; e++) {
                Expr part = mul(sub(v(vel[e]), v(moving[e])), v(n[e]));
                along = along == null ? part : add(along, part);
            }
            LocalVar outward = near.let("sout", along);
            LocalVar[] next = new LocalVar[3];
            for (int e = 0; e < 3; e++) {
                // Outside: what moved toward it dropped. Inside: the material's, and wet, what moved out kept.
                next[e] = near.let("snext", sub(v(vel[e]), mul(min(v(outward), f(0)), v(n[e]))));
            }
            near.when(gt(v(isIn), f(0)), in -> {
                for (int e = 0; e < 3; e++) {
                    in.set(next[e], add(v(moving[e]), mul(mul(v(wet), max(v(outward), f(0))), v(n[e]))));
                }
            });
            near.when(gt(v(wet), f(0)), w -> {
                for (int a = 0; a < 3; a++) {
                    w.store(impulse[a], v(node), add(load(impulse[a], v(node)),
                            mul(v(mass), sub(v(vel[a]), v(next[a])))));
                }
            });
            for (int a = 0; a < 3; a++) {
                near.set(vel[a], v(next[a]));
            }
        });
    }

    /** Invocations that sum the impulses in {@link #loadParts}, each a share of the nodes. */
    public static final int LOAD_PARTS = 256;
    /** The six sums: the impulse along x, y, z, and its moment about the solid's centre about x, y, z, in node units. */
    public static final int LOAD_WORDS = 6;
    static final String[] LOAD_PARTS_NAMES = {"solid", "gix", "giy", "giz", "loadParts"};
    static final String[] LOAD_SUM_NAMES = {"loadParts", "load"};
    public static final List<Buffer> LOAD_PARTS_BUFFERS = bind(LOAD_PARTS_NAMES);
    public static final List<Buffer> LOAD_SUM_BUFFERS = bind(LOAD_SUM_NAMES);

    /**
     * One invocation each of {@link #LOAD_PARTS}: the impulses the solid took at every {@code LOAD_PARTS}th node from its
     * own, summed, with their moments about the solid's centre, into its six words of {@code loadParts}; and each node it
     * read set to zero, for the next interval to accumulate from. {@link #loadSum} adds the parts. So what the fluid did
     * to the solid comes back as six numbers, not three grids, and the grids are zeroed where they are.
     */
    public static Function loadParts(int nx, int ny, int nz) {
        List<Buffer> bs = LOAD_PARTS_BUFFERS;
        Buffer solid = bs.get(0);
        Buffer[] impulse = {bs.get(1), bs.get(2), bs.get(3)};
        Buffer parts = bs.get(4);
        Body b = new Body();
        LocalVar part = b.let("part", new Expr.InvocationId());
        b.when(lt(v(part), i(LOAD_PARTS)), t -> {
            LocalVar[] sum = new LocalVar[LOAD_WORDS];
            for (int k = 0; k < LOAD_WORDS; k++) {
                sum[k] = t.let("sum", f(0));
            }
            LocalVar[] centre = {t.let("cx", load(solid, i(0))), t.let("cy", load(solid, i(1))),
                    t.let("cz", load(solid, i(2)))};
            LocalVar node = t.let("node", v(part));
            t.loop(lt(v(node), i(nx * ny * nz)), each -> {
                LocalVar[] j = new LocalVar[3];
                for (int a = 0; a < 3; a++) {
                    j[a] = each.let("j", load(impulse[a], v(node)));
                    each.store(impulse[a], v(node), f(0));
                    each.set(sum[a], add(v(sum[a]), v(j[a])));
                }
                LocalVar[] r = {
                    each.let("rx", sub(toFloat(mod(v(node), i(nx))), v(centre[0]))),
                    each.let("ry", sub(toFloat(mod(div(v(node), i(nx)), i(ny))), v(centre[1]))),
                    each.let("rz", sub(toFloat(div(v(node), i(nx * ny))), v(centre[2])))};
                each.set(sum[3], add(v(sum[3]), sub(mul(v(r[1]), v(j[2])), mul(v(r[2]), v(j[1])))));
                each.set(sum[4], add(v(sum[4]), sub(mul(v(r[2]), v(j[0])), mul(v(r[0]), v(j[2])))));
                each.set(sum[5], add(v(sum[5]), sub(mul(v(r[0]), v(j[1])), mul(v(r[1]), v(j[0])))));
                each.set(node, add(v(node), i(LOAD_PARTS)));
            });
            for (int k = 0; k < LOAD_WORDS; k++) {
                t.store(parts, add(mul(v(part), i(LOAD_WORDS)), i(k)), v(sum[k]));
            }
        });
        return function("flip3LoadParts", b);
    }

    /** One invocation: {@link #loadParts}' six sums added over the parts, into {@code load}. */
    public static Function loadSum() {
        List<Buffer> bs = LOAD_SUM_BUFFERS;
        Buffer parts = bs.get(0);
        Buffer out = bs.get(1);
        Body b = new Body();
        LocalVar one = b.let("one", new Expr.InvocationId());
        b.when(lt(v(one), i(1)), t -> {
            for (int k = 0; k < LOAD_WORDS; k++) {
                int word = k;
                LocalVar sum = t.let("total", f(0));
                LocalVar part = t.let("p", i(0));
                t.loop(lt(v(part), i(LOAD_PARTS)), each -> {
                    each.set(sum, add(v(sum), load(parts, add(mul(v(part), i(LOAD_WORDS)), i(word)))));
                    each.set(part, add(v(part), i(1)));
                });
                t.store(out, i(k), v(sum));
            }
        });
        return function("flip3LoadSum", b);
    }

    /**
     * What the fluid did to {@code solid}, from {@link #loadSum}'s six sums: the impulse in node units and its moment
     * about the centre, over the interval, to the contract's newtons and newton-metres. See {@link #solidLoad(float[],
     * float[], float[], int, int, Solid, double, double, double, double)} for the units.
     */
    public static Load solidLoad(float[] sums, double cell, double density, double rho0, double seconds) {
        double mass = density * cell * cell * cell / rho0;
        double force = mass * cell / seconds;
        double torque = force * cell;
        return new Load(sums[0] * force, sums[1] * force, sums[2] * force, sums[3] * torque, sums[4] * torque,
                sums[5] * torque);
    }

    /**
     * {@code solid} as the {@code solid} buffer holds it: in node units, its centre at {@code x / cell} nodes along x
     * and its velocity {@code u / cell} nodes a second; the orientation and the spin are the same in either. As 32-bit
     * words.
     *
     * @param cell the node spacing, in metres
     */
    public static int[] solid(Solid solid, double cell) {
        double[] values = {solid.x() / cell, solid.y() / cell, solid.z() / cell, solid.qx(), solid.qy(), solid.qz(),
                solid.qw(), solid.hx() / cell, solid.hy() / cell, solid.hz() / cell, solid.u() / cell,
                solid.v() / cell, solid.w() / cell, solid.ox(), solid.oy(), solid.oz()};
        int[] words = new int[SOLID_WORDS];
        for (int k = 0; k < SOLID_WORDS; k++) {
            words[k] = Float.floatToRawIntBits((float) values[k]);
        }
        return words;
    }

    /**
     * What the fluid did to {@code solid} over {@code seconds}, from the impulses its nodes gave it, {@code gix, giy, giz}
     * per node as the grid accumulated them: their sum over the interval is the force, and the sum of each node's offset
     * from the centre crossed with its impulse is the torque. Node units to the contract's: a node of rest fluid is
     * {@code density · cell³} kilograms over the rest density {@code rho0}, and a node unit of velocity {@code cell}
     * metres a second.
     *
     * @param density the fluid's density at rest, in kilograms a cubic metre
     * @param rho0    its rest density in the simulation's own units, as {@link #params} takes it
     */
    public static Load solidLoad(float[] gix, float[] giy, float[] giz, int nx, int ny, Solid solid, double cell,
                            double density, double rho0, double seconds) {
        double cx = solid.x() / cell;
        double cy = solid.y() / cell;
        double cz = solid.z() / cell;
        double fx = 0;
        double fy = 0;
        double fz = 0;
        double tx = 0;
        double ty = 0;
        double tz = 0;
        for (int node = 0; node < gix.length; node++) {
            double ix = gix[node];
            double iy = giy[node];
            double iz = giz[node];
            if (ix == 0 && iy == 0 && iz == 0) {
                continue;
            }
            double rx = node % nx - cx;
            double ry = (node / nx) % ny - cy;
            double rz = node / (nx * ny) - cz;
            fx += ix;
            fy += iy;
            fz += iz;
            tx += ry * iz - rz * iy;
            ty += rz * ix - rx * iz;
            tz += rx * iy - ry * ix;
        }
        double mass = density * cell * cell * cell / rho0;
        double force = mass * cell / seconds;
        double torque = force * cell;
        return new Load(fx * force, fy * force, fz * force, tx * torque, ty * torque, tz * torque);
    }

    // --- advect --------------------------------------------------------------------------------------------

    /**
     * One invocation per particle, over the same 27 weights the scatter used. The particle takes the grid's velocity
     * {@code Σ w·vᵢ} and its affine velocity {@code C = 4·Σ w·vᵢ ⊗ (xᵢ − xₚ)}. Its {@code J} grows by {@code dt·tr C}
     * and it moves by its new velocity; past a wall it is put back inside with the velocity into the wall dropped.
     */
    public static Function advect(int nx, int ny, int nz) {
        return advect(nx, ny, nz, false);
    }

    /** {@link #advect}, and then each particle's {@link Plastic3} stress taken a step on with the new {@code C}. */
    public static Function plasticAdvect(int nx, int ny, int nz) {
        return advect(nx, ny, nz, true);
    }

    private static Function advect(int nx, int ny, int nz, boolean plastic) {
        Body b = new Body();
        List<Buffer> bs = plastic ? PLASTIC_ADVECT_BUFFERS : ADVECT_BUFFERS;
        Buffer[] at = {bs.get(0), bs.get(1), bs.get(2)};
        Buffer[] velocity = {bs.get(3), bs.get(4), bs.get(5)};
        Buffer mass = bs.get(6);
        Buffer volume = bs.get(7);
        List<Buffer> affine = bs.subList(8, 17);
        Buffer[] grid = {bs.get(17), bs.get(18), bs.get(19)};
        Buffer params = bs.get(20);
        int[] size = {nx, ny, nz};

        LocalVar p = b.let("p", new Expr.InvocationId());
        b.when(lt(v(p), new Expr.InvocationCount()), live -> live.when(gt(load(mass, v(p)), f(0)), t -> {
            Stencil3 stencil = Stencil3.of(t, v(p), nx, ny, nz, at[0], at[1], at[2]);
            LocalVar[] vel = {t.let("uu", f(0)), t.let("vv", f(0)), t.let("ww", f(0))};
            LocalVar[] sum = new LocalVar[9];
            for (int a = 0; a < 9; a++) {
                sum[a] = t.let("sum", f(0));
            }
            for (int k = 0; k < 27; k++) {
                LocalVar wgt = stencil.weight(t, k);
                LocalVar[] d = {stencil.dx(t, k), stencil.dy(t, k), stencil.dz(t, k)};
                LocalVar node = t.let("node", add(v(stencil.base()), i(stencil.offset(k, nx, ny))));
                for (int a = 0; a < 3; a++) {
                    LocalVar node_a = t.let("ua", mul(v(wgt), load(grid[a], v(node))));
                    t.set(vel[a], add(v(vel[a]), v(node_a)));
                    for (int e = 0; e < 3; e++) {
                        t.set(sum[3 * a + e], add(v(sum[3 * a + e]), mul(v(node_a), v(d[e]))));
                    }
                }
            }
            LocalVar dt = t.let("dt", load(params, i(DT)));
            LocalVar[] c = new LocalVar[9];
            for (int a = 0; a < 9; a++) {
                c[a] = t.let("c", mul(f(4), v(sum[a])));
            }
            LocalVar[] position = new LocalVar[3];
            for (int a = 0; a < 3; a++) {
                position[a] = t.let("pos", add(load(at[a], v(p)), mul(v(dt), v(vel[a]))));
                keepInside(t, position[a], vel[a], size[a]);
                t.store(at[a], v(p), v(position[a]));
                t.store(velocity[a], v(p), v(vel[a]));
            }
            for (int a = 0; a < 9; a++) {
                t.store(affine.get(a), v(p), v(c[a]));
            }
            LocalVar j = t.let("j", mul(load(volume, v(p)), add(f(1), mul(v(dt), add(v(c[0]), add(v(c[4]), v(c[8])))))));
            t.store(volume, v(p), clamp(v(j), f(1 / J_BOUND), f(J_BOUND)));
            if (plastic) {
                Plastic3.update(t, v(p), bs.subList(21, 27).toArray(new Buffer[0]), c, dt, bs.get(27), bs.get(28));
            }
        }));
        return function(plastic ? "flip3PlasticAdvect" : "flip3Advect", b);
    }

    // --- level of detail -----------------------------------------------------------------------------------

    /** Slots in a group: the particles one cell was seeded with, which travel together. */
    public static final int GROUP = 8;

    /** The share of what still has to move that moves in one call: a group closes on its target by this much a frame. */
    static final float BLEND = 0.15f;

    /** Once what still has to move is this share of the group's mass, the rest moves at once: the blend is a fade, not a tail. */
    static final float SNAP = 0.002f;

    /** A group whose masses are within this share of the group's mass of the equal shares is done. */
    static final float SETTLED = 1e-6f;

    /** How far from the group's centre a slot that joins is put, along each axis, either way. */
    static final float JOIN_OFFSET = 0.25f;

    static final String[] LOD_NAMES = names(PARTICLE, "level", "target", "stay");
    public static final List<Buffer> LOD_BUFFERS = bind(LOD_NAMES);

    /**
     * One invocation per group of {@link #GROUP} slots: it moves the group toward {@code target} active slots, a little each
     * call. A slot is active while it has mass, and {@code stay} says which are meant to be: the group's mass is to be shared
     * equally among those, and this moves it there.
     *
     * <p><b>Leaving.</b> When the group has more slots meant to stay than it was asked for, the ones nearest the group's
     * mean position stop staying, so the rest stay spread out. They keep their place and their state and lose mass, a share
     * of what they have each call, and the stayers gain it in equal parts.
     *
     * <p><b>Joining.</b> When it has fewer, slots that are not staying stay again. A slot that is empty is first put at the
     * group's mean position, {@link #JOIN_OFFSET} off along each axis according to its place in the group, with the mean velocity
     * as it is there (the mean velocity plus the mean {@code C} times the offset), the mean {@code C} and the mean {@code J},
     * and then gains mass as a stayer does.
     *
     * <p><b>The sums.</b> What a stayer gains arrives as a mass-weighted average: its velocity, {@code C} and {@code J}
     * become the average of what it had and the mean of the givers', weighted by mass. So the group's mass, momentum and
     * {@code Σ m·J} are the same after every call as before it. Positions are left where they are, so the group's centre
     * of mass moves a little, by the offset of a slot that joins or the distance a leaver was from the mean.
     */
    public static Function lod(int nx, int ny, int nz, int groups) {
        Body b = new Body();
        List<Buffer> bs = LOD_BUFFERS;
        List<Buffer> fields = bs.subList(0, PARTICLE.length);
        Buffer level = bs.get(PARTICLE.length);
        Buffer target = bs.get(PARTICLE.length + 1);
        Buffer stay = bs.get(PARTICLE.length + 2);
        int[] size = {nx, ny, nz};
        int mass = List.of(PARTICLE).indexOf("m");
        int volume = List.of(PARTICLE).indexOf("j");

        LocalVar g = b.let("g", new Expr.InvocationId());
        b.when(lt(v(g), i(groups)), t -> {
            LocalVar base = t.let("base", mul(v(g), i(GROUP)));
            LocalVar[] m = new LocalVar[GROUP];
            LocalVar[] keep = new LocalVar[GROUP];
            LocalVar total = t.let("total", f(0));
            LocalVar count = t.let("count", f(0));
            for (int s = 0; s < GROUP; s++) {
                m[s] = t.let("m", load(fields.get(mass), add(v(base), i(s))));
                keep[s] = t.let("keep", load(stay, add(v(base), i(s))));
                t.set(total, add(v(total), v(m[s])));
                t.set(count, add(v(count), v(keep[s])));
            }
            LocalVar want = t.let("want", clamp(load(target, v(g)), f(1), f(GROUP)));
            // How far the masses are from the equal shares of the slots meant to stay: nothing, when the group is done.
            LocalVar share = t.let("share", div(v(total), max(v(count), f(1))));
            LocalVar spare = t.let("spare", f(0));
            for (int s = 0; s < GROUP; s++) {
                t.set(spare, add(v(spare), max(sub(v(m[s]), mul(v(keep[s]), v(share))), f(0))));
            }
            LocalVar work = t.let("work", f(0));
            t.when(gt(v(spare), mul(v(total), f(SETTLED))), w -> w.set(work, f(1)));
            t.when(gt(abs(sub(v(count), v(want))), f(0.5)), w -> w.set(work, f(1)));
            t.when(gt(v(total), f(0)), live -> live.when(gt(v(work), f(0.5)), a -> {
                LocalVar inv = a.let("inv", div(f(1), v(total)));
                // The mass-weighted mean of every field but the mass: where the group is, how it moves, what it is.
                LocalVar[] mean = new LocalVar[PARTICLE.length];
                for (int fld = 0; fld < PARTICLE.length; fld++) {
                    if (fld == mass) {
                        continue;
                    }
                    mean[fld] = a.let("mean", f(0));
                    for (int s = 0; s < GROUP; s++) {
                        a.set(mean[fld], add(v(mean[fld]), mul(v(m[s]), load(fields.get(fld), add(v(base), i(s))))));
                    }
                    a.set(mean[fld], mul(v(mean[fld]), v(inv)));
                }

                // Too many meant to stay: the ones nearest the mean position stop, one at a time.
                LocalVar remove = a.let("remove", max(sub(v(count), v(want)), f(0)));
                LocalVar[] near = new LocalVar[GROUP];
                for (int s = 0; s < GROUP; s++) {
                    near[s] = a.let("near", f(0));
                    for (int axis = 0; axis < 3; axis++) {
                        LocalVar d = a.let("d", sub(load(fields.get(axis), add(v(base), i(s))), v(mean[axis])));
                        a.set(near[s], add(v(near[s]), mul(v(d), v(d))));
                    }
                }
                for (int round = 0; round < GROUP - 1; round++) {
                    a.when(gt(v(remove), f(0.5)), r -> {
                        LocalVar best = r.let("best", f(-1));
                        LocalVar bestAt = r.let("bestAt", f(Float.MAX_VALUE));
                        for (int s = 0; s < GROUP; s++) {
                            int slot = s;
                            r.when(gt(v(keep[slot]), f(0.5)), k -> k.when(lt(v(near[slot]), v(bestAt)), c -> {
                                c.set(bestAt, v(near[slot]));
                                c.set(best, f(slot));
                            }));
                        }
                        for (int s = 0; s < GROUP; s++) {
                            int slot = s;
                            r.when(eq(v(best), f(slot)), c -> c.set(keep[slot], f(0)));
                        }
                        r.set(remove, sub(v(remove), f(1)));
                    });
                }

                // Too few: slots that are not staying stay again, and an empty one is set down at the group's mean first.
                LocalVar join = a.let("join", max(sub(v(want), v(count)), f(0)));
                for (int s = 0; s < GROUP; s++) {
                    int slot = s;
                    a.when(lt(v(keep[slot]), f(0.5)), k -> k.when(gt(v(join), f(0.5)), c -> {
                        c.set(keep[slot], f(1));
                        c.set(join, sub(v(join), f(1)));
                        c.when(not(gt(v(m[slot]), f(0))), fresh -> {
                            float[] offset = new float[3];
                            for (int axis = 0; axis < 3; axis++) {
                                offset[axis] = (((slot >> axis) & 1) - 0.5f) * 2 * JOIN_OFFSET;
                            }
                            Expr at = add(v(base), i(slot));
                            for (int axis = 0; axis < 3; axis++) {
                                fresh.store(fields.get(axis), at, clamp(add(v(mean[axis]), f(offset[axis])), f(WALL),
                                        f(size[axis] - 1 - WALL)));
                                // The velocity there: the mean, and the mean C times the offset.
                                Expr velocity = v(mean[3 + axis]);
                                for (int e = 0; e < 3; e++) {
                                    velocity = add(velocity, mul(v(mean[8 + 3 * axis + e]), f(offset[e])));
                                }
                                fresh.store(fields.get(3 + axis), at, velocity);
                            }
                            fresh.store(fields.get(volume), at, v(mean[volume]));
                            for (int e = 0; e < 9; e++) {
                                fresh.store(fields.get(8 + e), at, v(mean[8 + e]));
                            }
                        });
                    }));
                }

                // The shares those meant to stay now have, and who has too much and who too little.
                LocalVar stayers = a.let("stayers", f(0));
                for (int s = 0; s < GROUP; s++) {
                    a.set(stayers, add(v(stayers), v(keep[s])));
                }
                LocalVar equal = a.let("equal", div(v(total), max(v(stayers), f(1))));
                LocalVar[] extra = new LocalVar[GROUP];
                LocalVar[] lack = new LocalVar[GROUP];
                LocalVar movable = a.let("movable", f(0));
                for (int s = 0; s < GROUP; s++) {
                    extra[s] = a.let("extra", max(sub(v(m[s]), mul(v(keep[s]), v(equal))), f(0)));
                    lack[s] = a.let("lack", max(sub(mul(v(keep[s]), v(equal)), v(m[s])), f(0)));
                    a.set(movable, add(v(movable), v(extra[s])));
                }
                LocalVar rate = a.let("rate", f(BLEND));
                a.when(lt(v(movable), mul(v(total), f(SNAP))), q -> q.set(rate, f(1)));
                a.when(gt(v(movable), f(0)), x -> {
                    LocalVar[] gain = new LocalVar[GROUP];
                    for (int s = 0; s < GROUP; s++) {
                        gain[s] = x.let("gain", mul(v(rate), v(lack[s])));
                    }
                    LocalVar inverse = x.let("inverse", div(f(1), v(movable)));
                    // What the givers have, averaged by how much each gives; the stayers move toward it by what they gain.
                    for (int fld = 3; fld < PARTICLE.length; fld++) {
                        if (fld == mass) {
                            continue;
                        }
                        Buffer buffer = fields.get(fld);
                        LocalVar given = x.let("given", f(0));
                        for (int s = 0; s < GROUP; s++) {
                            x.set(given, add(v(given), mul(v(extra[s]), load(buffer, add(v(base), i(s))))));
                        }
                        x.set(given, mul(v(given), v(inverse)));
                        for (int s = 0; s < GROUP; s++) {
                            int slot = s;
                            x.when(gt(v(gain[slot]), f(0)), rcv -> rcv.store(buffer, add(v(base), i(slot)),
                                    div(add(mul(v(m[slot]), load(buffer, add(v(base), i(slot)))),
                                            mul(v(gain[slot]), v(given))), add(v(m[slot]), v(gain[slot])))));
                        }
                    }
                    for (int s = 0; s < GROUP; s++) {
                        x.store(fields.get(mass), add(v(base), i(s)),
                                sub(add(v(m[s]), v(gain[s])), mul(v(rate), v(extra[s]))));
                    }
                });
                for (int s = 0; s < GROUP; s++) {
                    a.store(stay, add(v(base), i(s)), v(keep[s]));
                }
                a.store(level, v(g), v(stayers));
            }));
        });
        return function("flip3Lod", b);
    }

    /** Eye position in nodes (3), the distance inside which every slot is active, and the fewest slots a group may merge to. */
    public static final int VIEW_COUNT = 5;

    /** How far past a level's range the camera has to go before the level changes, so a group on a boundary does not flicker. */
    static final float HYSTERESIS = 1.25f;

    static final String[] TARGET_NAMES = {"x", "y", "z", "level", "target", "view"};
    public static final List<Buffer> TARGET_BUFFERS = bind(TARGET_NAMES);

    /**
     * One invocation per group: the {@code target} its distance from the eye asks for. Within {@code near} of the eye every slot
     * is active; each doubling of the distance halves them, down to {@code floor}. A group keeps the level it has while its
     * distance is within {@link #HYSTERESIS} of that level's range, and slot 0 stands for the group's place, since it is the one
     * that is always active.
     */
    public static Function lodTarget(int groups) {
        Body b = new Body();
        List<Buffer> bs = TARGET_BUFFERS;
        Buffer level = bs.get(3);
        Buffer target = bs.get(4);
        Buffer view = bs.get(5);

        LocalVar g = b.let("g", new Expr.InvocationId());
        b.when(lt(v(g), i(groups)), t -> {
            LocalVar slot = t.let("slot", mul(v(g), i(GROUP)));
            LocalVar d2 = t.let("d2", f(0));
            for (int a = 0; a < 3; a++) {
                LocalVar d = t.let("d", sub(load(bs.get(a), v(slot)), load(view, i(a))));
                t.set(d2, add(v(d2), mul(v(d), v(d))));
            }
            LocalVar near = t.let("near", load(view, i(3)));
            LocalVar n2 = t.let("n2", mul(v(near), v(near)));
            LocalVar floor = t.let("floor", load(view, i(4)));
            LocalVar n = t.let("n", load(level, v(g)));
            LocalVar want = t.let("want", f(GROUP));
            for (int k = 0; k < 3; k++) {
                float ratio = (float) Math.pow(4, k);           // the squared distance at which the level halves
                int k2 = k;
                t.when(not(lt(v(d2), mul(v(n2), f(ratio)))), far -> far.set(want, f(GROUP >> (k2 + 1))));
            }
            t.set(want, max(v(want), v(floor)));
            // The range of the level it has, widened: [lo, hi) in squared distances, in units of near².
            LocalVar keep = t.let("keep", f(0));
            for (int level2 = GROUP, k = 0; level2 >= 1; level2 /= 2, k++) {
                float lo = k == 0 ? -1 : (float) Math.pow(4, k - 1) / (HYSTERESIS * HYSTERESIS);
                float hi = level2 == 1 ? Float.MAX_VALUE : (float) Math.pow(4, k) * HYSTERESIS * HYSTERESIS;
                int own = level2;
                t.when(eq(v(n), f(own)), a -> a.when(not(lt(v(d2), mul(v(n2), f(lo)))), c -> c.when(
                        lt(v(d2), mul(v(n2), f(hi))), keepIt -> keepIt.set(keep, f(1)))));
            }
            t.when(gt(v(keep), f(0.5)), stay -> stay.when(not(lt(v(n), v(floor))), s -> s.set(want, v(n))));
            t.store(target, v(g), v(want));
        });
        return function("flip3LodTarget", b);
    }

    /** A coordinate past a wall back to the wall's inside, and the velocity into that wall dropped. */
    private static void keepInside(Body b, LocalVar at, LocalVar velocity, int size) {
        float lo = WALL;
        float hi = size - 1 - WALL;
        b.when(lt(v(at), f(lo)), t -> {
            t.set(at, f(lo));
            t.set(velocity, max(v(velocity), f(0)));
        });
        b.when(gt(v(at), f(hi)), t -> {
            t.set(at, f(hi));
            t.set(velocity, min(v(velocity), f(0)));
        });
    }

    /**
     * A particle's 3×3×3 stencil: its lowest node {@code base}, the particle's offset from it {@code off}
     * in {@code [½, 3/2]}, and the quadratic B-spline weights along each axis, as {@link Flip}'s has them in two.
     * Node {@code k} is {@code k % 3} along, {@code (k / 3) % 3} up and {@code k / 9} deep from {@code base}.
     */
    record Stencil3(LocalVar base, LocalVar[] off, LocalVar[][] w) {

        static Stencil3 of(Body b, Expr p, int nx, int ny, int nz, Buffer px, Buffer py, Buffer pz) {
            int[] size = {nx, ny, nz};
            Buffer[] at = {px, py, pz};
            LocalVar[] cell = new LocalVar[3];
            LocalVar[] off = new LocalVar[3];
            LocalVar[][] weights = new LocalVar[3][];
            for (int a = 0; a < 3; a++) {
                LocalVar x = b.let("x", clamp(load(at[a], p), f(0.5), f(size[a] - 1.5)));
                // x − ½ is never negative, so truncation is the floor.
                cell[a] = b.let("cell", toInt(min(sub(v(x), f(0.5)), f(size[a] - 3))));
                off[a] = b.let("off", sub(v(x), toFloat(v(cell[a]))));
                weights[a] = weights(b, off[a]);
            }
            LocalVar base = b.let("base", add(mul(add(mul(v(cell[2]), i(ny)), v(cell[1])), i(nx)), v(cell[0])));
            return new Stencil3(base, off, weights);
        }

        /** {@code ½(3/2 − f)²}, {@code 3/4 − (f − 1)²}, {@code ½(f − ½)²}: they sum to one for every {@code f}. */
        private static LocalVar[] weights(Body b, LocalVar f) {
            LocalVar a = b.let("a", sub(f(1.5), v(f)));
            LocalVar c = b.let("c", sub(v(f), f(1)));
            LocalVar e = b.let("e", sub(v(f), f(0.5)));
            return new LocalVar[] {b.let("w0", mul(f(0.5), mul(v(a), v(a)))),
                    b.let("w1", sub(f(0.75), mul(v(c), v(c)))), b.let("w2", mul(f(0.5), mul(v(e), v(e))))};
        }

        LocalVar weight(Body b, int k) {
            return b.let("wgt", mul(v(w[0][k % 3]), mul(v(w[1][(k / 3) % 3]), v(w[2][k / 9]))));
        }

        /** {@code xᵢ − xₚ} for node {@code k}, along x, y and z. */
        LocalVar dx(Body b, int k) {
            return b.let("dx", sub(f(k % 3), v(off[0])));
        }

        LocalVar dy(Body b, int k) {
            return b.let("dy", sub(f((k / 3) % 3), v(off[1])));
        }

        LocalVar dz(Body b, int k) {
            return b.let("dz", sub(f(k / 9), v(off[2])));
        }

        /** Node {@code k}'s index from {@code base}. */
        int offset(int k, int nx, int ny) {
            return (k / 9) * nx * ny + ((k / 3) % 3) * nx + k % 3;
        }
    }

    // --- the sort by cell ------------------------------------------------------------------------------------

    public static final Buffer SORT_X = new Buffer("x", 0, F32);
    public static final Buffer SORT_Y = new Buffer("y", 1, F32);
    public static final Buffer SORT_Z = new Buffer("z", 2, F32);
    public static final Buffer SORT_COUNTS = new Buffer("counts", 3, Body.I32);
    public static final Buffer SORT_KEYS = new Buffer("keys", 4, Body.I32);
    public static final Buffer SORT_RANKS = new Buffer("ranks", 5, Body.I32);

    /** Every buffer {@link #sortCount} binds, in binding order. */
    public static final List<Buffer> SORT_COUNT_BUFFERS = List.of(SORT_X, SORT_Y, SORT_Z, SORT_COUNTS, SORT_KEYS,
            SORT_RANKS);

    /** The cells a sort by cell keys over: one for each node but the last along each axis. */
    public static int sortCells(int nx, int ny, int nz) {
        return (nx - 1) * (ny - 1) * (nz - 1);
    }

    /**
     * The first pass of a {@link dev.supirvast.vastir.pass.CountingSort} of the particles by the cell they are in, row
     * by row as the nodes are: one invocation a particle. The scatter is direct, so the order is not needed for what it
     * computes; it is for how fast. Particles that start in order drift out of it as the fluid moves, and then each
     * warp's 27 nodes a particle are scattered over the grid instead of shared, and a step slows (by a fifth over
     * 24,000 steps of still water at 40³). The counts are {@code CountingSort.length(sortCells)} long and zero on entry.
     */
    public static Function sortCount(int nx, int ny, int nz) {
        Body b = new Body();
        LocalVar p = b.let("p", new Expr.InvocationId());
        b.when(lt(v(p), new Expr.InvocationCount()), t -> {
            LocalVar cx = t.let("cx", toInt(clamp(load(SORT_X, v(p)), f(0), f(nx - 2))));
            LocalVar cy = t.let("cy", toInt(clamp(load(SORT_Y, v(p)), f(0), f(ny - 2))));
            LocalVar cz = t.let("cz", toInt(clamp(load(SORT_Z, v(p)), f(0), f(nz - 2))));
            dev.supirvast.vastir.pass.CountingSort.count(t, v(p),
                    add(mul(add(mul(v(cz), i(ny - 1)), v(cy)), i(nx - 1)), v(cx)), SORT_COUNTS, SORT_KEYS, SORT_RANKS);
        });
        return function("sortCount3", b);
    }

    /** The sorted fields in, then the particle fields out, {@code fields} each. */
    public static List<Buffer> copyBuffers(int fields) {
        List<Buffer> buffers = new ArrayList<>();
        for (int k = 0; k < 2 * fields; k++) {
            buffers.add(new Buffer((k < fields ? "sorted" : "p") + (k % fields), k, F32));
        }
        return List.copyOf(buffers);
    }

    /** One invocation a particle: the sort's output copied back over the particles, so they keep their buffers. */
    public static Function copy(int fields) {
        List<Buffer> buffers = copyBuffers(fields);
        Body b = new Body();
        LocalVar p = b.let("p", new Expr.InvocationId());
        b.when(lt(v(p), new Expr.InvocationCount()), t -> {
            for (int k = 0; k < fields; k++) {
                t.store(buffers.get(fields + k), v(p), load(buffers.get(k), v(p)));
            }
        });
        return function("sortCopy3", b);
    }

    private static int bits(double value) {
        return Float.floatToRawIntBits((float) value);
    }

    private static Function function(String name, Body b) {
        return new Function(name, new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }
}
