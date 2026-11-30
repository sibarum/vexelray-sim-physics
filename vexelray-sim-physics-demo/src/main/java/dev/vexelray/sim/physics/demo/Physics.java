package dev.vexelray.sim.physics.demo;

import dev.supirvast.vastir.tools.GpuContext;
import dev.vexelray.framework.api.Component;
import dev.vexelray.framework.api.Subscribe;
import dev.vexelray.framework.core.Timer;
import dev.vexelray.gui.core.Feed;
import dev.vexelray.gui.core.Feeds;
import dev.vexelray.gui.core.app.ComputeQueue;
import dev.vexelray.sim.core.coupling.Load;
import dev.vexelray.sim.core.coupling.Solid;
import dev.vexelray.sim.core.gui.AppCompute;
import dev.vexelray.sim.core.gui.FeedKeeper;
import dev.vexelray.sim.fluid.gui.Caustics;
import dev.vexelray.sim.fluid.gui.Bubbles;
import dev.vexelray.sim.fluid.gui.ParticleSimulation3;
import dev.vexelray.sim.fluid.gui.Spray;
import dev.vexelray.sim.fluid.particle.Flip3;
import dev.vexelray.sim.fluid.particle.Sizes;
import dev.vexelray.sim.physics.CoupledBodies;
import dev.vexelray.sim.physics.Coupling;
import dev.vexelray.sim.physics.demo.Messages.Clock;
import dev.vexelray.sim.physics.demo.Messages.Hull;
import dev.vexelray.sim.physics.demo.Messages.Air;
import dev.vexelray.sim.physics.demo.Messages.Kick;
import dev.vexelray.sim.physics.demo.Messages.Push;
import dev.vexelray.sim.physics.demo.Messages.Light;
import dev.vexelray.sim.physics.demo.Messages.Next;
import dev.vexelray.sim.physics.demo.Messages.Report;
import dev.vexelray.sim.physics.demo.Messages.Showing;
import dev.vexelray.sim.physics.demo.Messages.Shown;
import dev.vexelray.sim.physics.demo.Messages.Start;
import dev.vexelray.sim.physics.gui.CoupledBoxes;
import dev.vexelray.sim.physics.gui.CoupledWater;
import dev.vexelray.sim.rigid.box.BoxStep;
import dev.vexelray.sim.rigid.box.Boxes;
import dev.vexelray.sim.rigid.gui.BoxSimulation;
import dev.vexelray.sim.rigid.gui.RigidTechnique;
import sibarum.atchung.Sender;

import java.time.Duration;
import java.util.Map;
import java.util.Random;
import java.util.TreeMap;

/**
 * The physics, on a lane of its own: water (vexelray-sim-fluid's three-dimensional MLS-MPM) and a box
 * (vexelray-sim-rigid's), both on the compute queue the application lent, coupled through the boundary contract by a
 * {@link Coupling} every two milliseconds, as {@code FloatingBoxTest} couples them. Each world step, a sixtieth of a second,
 * is the exchanges that fill it; then the water's grid and the box's step are kept in two device-written feeds, which
 * {@link Screen} draws in one picture.
 *
 * <h2>The world's time</h2>
 *
 * A fixed 60 Hz grid of world steps against the wall's time, paced by the framework's {@link Timer}, as each demo's own
 * physics lane paces itself. What is owed past {@link #MOST_BEHIND} steps is forgiven: when the exchanges cost more than
 * the wall gives them, the world slows, and the report says by how much.
 */
@Component(lane = "physics")
public final class Physics implements AutoCloseable {

    /** The world's step, in its own time. */
    static final double STEP_SECONDS = 1.0 / 60;
    private static final long STEP_NANOS = Math.round(STEP_SECONDS * 1e9);
    static final int MOST_BEHIND = 2;
    private static final int REPORT_EVERY = 3;

    /** Nodes along each side of the water's box at first, before the window has said how many. */
    static final int NODES = 40;
    /** The water's box, a metre across whatever its nodes. */
    static final double WIDTH = 1;
    private static final double G = 9.81;
    private static final double WATER = 1000;
    /**
     * Particles a cell: four, every other octant ({@link #octant}). Measured 2026-11-30 against eight, at 40 nodes:
     * the splash throws as much (42 parcels at most against 24), the box floats as near Archimedes (0.03 of a cell
     * against 0.09), in about 60% of the time ({@code SplashSizesTest} with {@code -Dsplash.ppc},
     * {@code FloatingBoxTest} with {@code -Dfloat.ppc}).
     */
    private static final int PPC = 4;
    /** The water's depth at rest, in metres: 14 cells at 40 nodes. */
    private static final double DEPTH = 14.0 / (NODES - 1);
    /** The share of its pull a stretched particle keeps at first: as {@link Screen} starts it. */
    static final double COHESION = 0.1;

    /**
     * The water's particles split where a splash stirs it faster than {@link #SPLIT} a second, down to an eighth, and come
     * back together where it is calmer than {@link #CALM} ({@link Sizes}); water thrown clear, where the grid holds under
     * {@link #THIN} of rest (under {@link #FINE} once broken to an eighth), flies as parcels of drops, which land again
     * over {@link #LAND} of rest, spread by {@link #SPREAD} of the way they fly, and halve past {@link #WIDEST} nodes
     * across. As {@code SplashSizesTest} has them.
     */
    private static final double SPLIT = 8;
    private static final double CALM = 3;
    private static final double THIN = 0.15;
    private static final double FINE = 0.45;
    private static final double LAND = 0.6;
    private static final double SPREAD = 0.05;
    private static final double WIDEST = 0.5;

    /**
     * The water's particles at {@code nodes} along each side: {@link #PPC} a cell, filling the box inside its walls to
     * {@link #DEPTH}.
     */
    static int particles(int nodes) {
        return (nodes - 3) * (nodes - 3) * depthCells(nodes) * PPC;
    }

    private static int depthCells(int nodes) {
        return (int) Math.round(DEPTH * (nodes - 1) / WIDTH);
    }
    /** The box at first, before the window has said which: as {@link Screen} starts it. */
    static final Hull HULL = Hull.SLAB;
    /** Where the box is let go, aside from the tank's middle, in metres along x and z. */
    private static final double ASIDE_X = 0.07;
    private static final double ASIDE_Z = 0.04;
    /** The air stone under the box: how far aside of its middle, how wide, in metres, and how many bubbles a second. */
    private static final double AIR_ASIDE = 0.04;
    private static final double AIR_SPREAD = 0.03;
    private static final double AIR_RATE = 80;
    /** How often the water and the box exchange a solid and a load, in seconds. */
    private static final double EXCHANGE = 0.002;
    /** How long the water settles at the start, before the box is let go. */
    private static final double SETTLE = 0.3;
    private static final int SLOTS = 4;
    /** How many times water's own dispersion the light on the floor is bent apart by at first, so its fringes show. */
    static final double DISPERSION = 10;
    /** Toward the light, as the box's picture is lit, so the floor's light agrees with its shading. */
    private static final double[] SUN = RigidTechnique.light();

    private final Timer timer;
    private final Sender<Shown> shown;
    private final Sender<Report> report;
    private final Feeds feeds;
    private final ComputeQueue writer;
    private final GpuContext context;
    private final String problem;

    private ParticleSimulation3 water;
    private BoxSimulation box;
    private CoupledWater fluid;
    private Caustics caustics;
    private Coupling coupling;
    private FeedKeeper waterKeeper;
    private FeedKeeper boxKeeper;
    private Feed waterFeed;
    private Feed boxFeed;
    /** Each picture generation's feeds, kept until the window says it draws a later one ({@link Showing}). */
    private final TreeMap<Long, Feed> generations = new TreeMap<>();
    private long generation;
    private int n;
    private double cell;
    private int depth;
    private double dt;
    private int particles;
    private double cohesion = COHESION;
    private double density = 0.5 * WATER;
    private Hull hull = HULL;
    private double dispersion = DISPERSION;

    private boolean paused;
    /** The shoves held now, added a world step at a time. */
    private Push push = Push.NONE;
    /** Whether air is let out of the floor under the box. */
    private boolean air;
    private long period = STEP_NANOS;
    private long anchor = System.nanoTime();
    private long since;
    private long woken;
    private long steps;
    private double stepMs;
    private long windowSteps;
    private long windowStart = System.nanoTime();
    private double keepingUp = 1;

    public Physics(ComputeQueue queue, Feeds feeds, Timer timer, Sender<Shown> shown, Sender<Report> report) {
        this.timer = timer;
        this.shown = shown;
        this.report = report;
        this.feeds = feeds;
        this.writer = queue;
        this.context = AppCompute.on(queue).orElse(null);
        this.problem = context == null
                ? "No queue that computes on this GPU (" + queue.why() + "), so there is no physics to draw." : "";
        if (context == null) {
            report.send(new Report(0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, problem));
        }
    }

    /**
     * The water still and the box let go above it: the simulations, their feeds and the coupling made the first time, on
     * this lane, which takes a while, and again whenever the water's nodes change; every time after, the water put back
     * and settled, and the box let go again.
     */
    @Subscribe
    public void start(Start s) {
        if (context == null) {
            return;
        }
        density = s.density();
        hull = s.hull();
        cohesion = s.cohesion();
        if (water == null || s.nodes() != n) {
            make(s.nodes());
        }
        water.load(particles(), new float[3][2 * particles], mass(), waterParams());
        caustics.emptyBubbles();                                     // the air the water held before, gone with it
        fluid.solid(Solid.resting(0, 0, 0, 0, 0, 0));                 // nothing in the water while it settles
        fluid.advance((int) Math.round(SETTLE / dt));
        fluid.load(Solid.resting(0, 0, 0, 0, 0, 0), SETTLE);          // and nothing owed to it
        // A little off the tank's middle, turned about z, and raised so its lowest corner is the drop above the water.
        double a = Math.toRadians(s.tilt());
        double reach = hull.hx * Math.abs(Math.sin(a)) + hull.hy * Math.cos(a);
        box.start(new float[] {(float) (WIDTH / 2 + ASIDE_X)}, new float[] {(float) (surface() + reach + s.drop())},
                new float[] {(float) (WIDTH / 2 + ASIDE_Z)}, new float[1], new float[1], new float[1], new float[3][1],
                new float[][] {{0}, {0}, {(float) Math.sin(a / 2)}, {(float) Math.cos(a / 2)}}, half(hull),
                new float[] {Boxes.BOX_SHAPE}, new float[] {(float) (1 / bodyMass())}, boxParams(coupling.interval()));
        // A new coupling, so its time starts again; the same simulations.
        coupling = new Coupling(fluid, new Held(new CoupledBoxes(box, Physics::boxParams)), 0, EXCHANGE);
        steps = 0;
        stepMs = 0;
        keep(0);
        rebase();
        report(true);
        step(new Next());
    }

    /**
     * A shove: the box started again where it is, as it is turned and moving, with the kick added to its velocity and
     * spin. The water and the coupling's time go on; the load is told again at the next exchange.
     */
    @Subscribe
    public void kick(Kick k) {
        if (coupling == null) {
            return;
        }
        shove(k.du(), k.dv(), k.dw(), k.dox(), k.doy(), k.doz());
        if (paused) {
            report(true);
        }
    }

    /**
     * The shoves held now: from the next exchange, a force and a torque on the box beside the water's, until they are
     * let go ({@link Held}). Nothing while the world is held, as no time passes.
     */
    @Subscribe
    public void push(Push p) {
        push = p;
    }

    /** Air let out of the floor under the box, or no longer: from the next world step. */
    @Subscribe
    public void air(Air a) {
        air = a.on();
    }

    /**
     * The boxes as the coupling sees them, with the held shoves added to the water's load at every exchange: a steady
     * force, so a held shove acts as one would, between the water's pushes, and the box is never started again for it.
     * The push is an acceleration, so the force is the box's mass times it, and the torque its inertia, turned into the
     * world's frame, times the angular one: a heavy box and a light one move alike.
     */
    private final class Held implements CoupledBodies {

        private final CoupledBodies boxes;

        Held(CoupledBodies boxes) {
            this.boxes = boxes;
        }

        @Override
        public Solid solid(int body) {
            return boxes.solid(body);
        }

        @Override
        public void load(int body, Load water) {
            Push p = push;
            if (p.none()) {
                boxes.load(body, water);
                return;
            }
            double m = bodyMass();
            double[] t = torque(boxes.solid(body), m, p.aox(), p.aoy(), p.aoz());
            boxes.load(body, new Load(water.fx() + m * p.au(), water.fy() + m * p.av(), water.fz() + m * p.aw(),
                    water.tx() + t[0], water.ty() + t[1], water.tz() + t[2]));
        }

        @Override
        public void advance(double seconds) {
            boxes.advance(seconds);
        }

        /** {@code I α} for a solid box of mass {@code m}: its inertia, {@code R diag(I) Rᵀ}, times {@code α}. */
        private double[] torque(Solid s, double m, double ax, double ay, double az) {
            double hx = hull.hx;
            double hy = hull.hy;
            double hz = hull.hz;
            double[] i = {m / 3 * (hy * hy + hz * hz), m / 3 * (hx * hx + hz * hz), m / 3 * (hx * hx + hy * hy)};
            double x = s.qx();
            double y = s.qy();
            double z = s.qz();
            double w = s.qw();
            double[][] r = {
                    {1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
                    {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
                    {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}};
            double[] a = {ax, ay, az};
            double[] body = new double[3];                      // Rᵀ α, scaled by the inertia about each axis
            for (int k = 0; k < 3; k++) {
                body[k] = i[k] * (r[0][k] * a[0] + r[1][k] * a[1] + r[2][k] * a[2]);
            }
            double[] out = new double[3];                       // and back into the world's frame
            for (int k = 0; k < 3; k++) {
                out[k] = r[k][0] * body[0] + r[k][1] * body[1] + r[k][2] * body[2];
            }
            return out;
        }
    }

    /** The box started again where it is, as it is turned and moving, with this added to its velocity and spin. */
    private void shove(double du, double dv, double dw, double dox, double doy, double doz) {
        Solid s = box.solid(0);
        box.start(new float[] {(float) s.x()}, new float[] {(float) s.y()}, new float[] {(float) s.z()},
                new float[] {(float) (s.u() + du)}, new float[] {(float) (s.v() + dv)},
                new float[] {(float) (s.w() + dw)},
                new float[][] {{(float) (s.ox() + dox)}, {(float) (s.oy() + doy)}, {(float) (s.oz() + doz)}},
                new float[][] {{(float) s.qx()}, {(float) s.qy()}, {(float) s.qz()}, {(float) s.qw()}}, half(hull),
                new float[] {Boxes.BOX_SHAPE}, new float[] {(float) (1 / bodyMass())}, boxParams(coupling.interval()));
    }

    /** How far the floor's light is bent apart by colour, at once, and in every step kept after. */
    @Subscribe
    public void light(Light l) {
        dispersion = l.dispersion();
        if (coupling != null) {
            keep(0);                                               // so a held world shows it too
        }
    }

    /** Held, or running again: the grid starts again from now, so nothing is owed for the time before. */
    @Subscribe
    public void clock(Clock c) {
        paused = c.paused();
        rebase();
        if (coupling != null) {
            report(true);                                           // so the window says it is held, or not
            step(new Next());
        }
    }

    /** One world step, if the grid says one is due, and the next asked for by the timer. */
    @Subscribe
    public void step(Next n) {
        if (coupling == null || paused) {
            return;
        }
        long now = System.nanoTime();
        long owed = (now - anchor) / period - since;
        if (owed > MOST_BEHIND) {
            anchor += (owed - MOST_BEHIND) * period;
            owed = MOST_BEHIND;
        }
        if (owed >= 1) {
            long start = System.nanoTime();
            coupling.run(STEP_SECONDS);
            keep(STEP_SECONDS);
            steps++;
            since++;
            windowSteps++;
            double ms = (System.nanoTime() - start) / 1e6;
            stepMs = stepMs == 0 ? ms : 0.9 * stepMs + 0.1 * ms;
            if (steps % REPORT_EVERY == 0) {
                report(false);
            }
        }
        long due = anchor + (since + 1) * period;
        long wait = due - System.nanoTime();
        if (wait <= 0) {
            timer.after(Duration.ofNanos(1), Messages.NEXT_TOPIC, new Next());
        } else if (due != woken) {
            woken = due;
            timer.after(Duration.ofNanos(wait), Messages.NEXT_TOPIC, new Next());
        }
    }

    /**
     * The water at {@code nodes} along each side, the coupling and the water's feed, a new generation told to the window;
     * the box and its feed the first time only. The water before goes at once; its feed once the window draws the new
     * one ({@link #showing}).
     */
    private void make(int nodes) {
        if (waterKeeper != null) {
            waterKeeper.close();
            caustics.close();
            water.close();
        }
        n = nodes;
        cell = WIDTH / (n - 1);
        depth = depthCells(n);
        particles = particles(n);
        // Twice the water's slots: the rest empty, for the splits to take.
        water = new ParticleSimulation3(ParticleSimulation3.prepareWithSolid(context, n, n, n, 2 * particles, true));
        water.sizes(Sizes.withParcels(Sizes.params(1.0 / PPC, 1.0 / (8 * PPC), SPLIT, CALM, 0.5, 1), cell,
                ParticleSimulation3.SIZES_EVERY, THIN, FINE, LAND, SPREAD, WIDEST));
        double fall = fall();
        dt = Flip3.stableStep(5 * fall * 5 * fall, 1, 2.5 * fall, 0.3);
        fluid = new CoupledWater(water, dt, cell, WATER, 1);
        if (box == null) {
            box = new BoxSimulation(context, new BoxStep(1, 1));
        }
        coupling = new Coupling(fluid, new Held(new CoupledBoxes(box, Physics::boxParams)), 0, EXCHANGE);
        caustics = water.caustics(1, Caustics.MAP, Caustics.PHOTONS, Bubbles.CAP, Spray.CAP);
        waterFeed = feeds.buffers(SLOTS, FeedKeeper.bytes(caustics.words()), writer);
        waterKeeper = caustics.keeper(waterFeed);
        generations.put(++generation, waterFeed);
        if (boxFeed == null) {
            // The box's picture is its shown buffer; start it once so the buffer is there to keep from.
            box.start(new float[1], new float[1], new float[1], new float[1], new float[1], new float[1],
                    new float[3][1], new float[][] {{0}, {0}, {0}, {1}}, half(hull),
                    new float[] {Boxes.BOX_SHAPE}, new float[] {1}, boxParams(coupling.interval()));
            boxFeed = feeds.buffers(SLOTS, FeedKeeper.bytes(box.shownWords()), writer);
            boxKeeper = FeedKeeper.beside(box.accelerator(), box.shown(), boxFeed);
        }
        shown.send(new Shown(generation, waterFeed, boxFeed, n, caustics.map(), caustics.bubbles(), caustics.spray(),
                WIDTH));
    }

    /** The window draws generation {@code id} now: the water's feeds before it are closed, as nothing will show them. */
    @Subscribe
    public void showing(Showing s) {
        Map<Long, Feed> older = generations.headMap(s.id(), false);
        older.values().forEach(Feed::close);
        older.clear();
    }

    /** The fastest the water can fall from its depth, in node spacings a second: what its stiffness is sized from. */
    private double fall() {
        return Math.sqrt(2 * (G / cell) * depth);
    }

    /**
     * The water's grid with the light its surface gathers on the floor, the box shadowing it, and the box's step, each
     * in a free slot of its feed, handed over at submission; the bubbles moved through {@code seconds} of the world's
     * time, none when nothing has been stepped.
     */
    private void keep(double seconds) {
        Solid s = coupling.solid() != null ? coupling.solid() : box.solid(0);
        // Under the box, a little to one side of its middle, so what rises into it has somewhere to run.
        caustics.air(s.x() + AIR_ASIDE, s.z(), AIR_SPREAD, air ? AIR_RATE : 0);
        caustics.run(SUN[0], SUN[1], SUN[2], dispersion, s, cell, seconds);
        long now = System.nanoTime();
        waterKeeper.keep(now);
        boxKeeper.keep(now);
    }

    private void rebase() {
        anchor = System.nanoTime();
        since = 0;
        woken = 0;
        windowSteps = 0;
        windowStart = anchor;
    }

    private void report(boolean always) {
        long now = System.nanoTime();
        if (paused) {
            keepingUp = 1;
        } else if (now - windowStart > 4 * period) {
            keepingUp = Math.min(1, windowSteps * (double) period / (now - windowStart));
            windowSteps = 0;
            windowStart = now;
        }
        Solid s = coupling.solid() != null ? coupling.solid() : box.solid(0);
        // The angle between the box's own up and the world's: its y axis turned, read off the quaternion.
        double up = 1 - 2 * (s.qx() * s.qx() + s.qz() * s.qz());
        double tilt = Math.toDegrees(Math.acos(Math.max(-1, Math.min(1, up))));
        report.send(new Report(coupling.time(), s.y(), expected(), s.v(), tilt, coupling.load().fy(),
                bodyMass() * G, density, keepingUp, stepMs, (int) Math.round(STEP_SECONDS / coupling.interval()),
                problem));
    }

    /**
     * Where Archimedes puts the box's centre at rest, floating level: under by its density's share, below the raised
     * surface. A box that floats on an edge (a cube near half the water's density) sits elsewhere.
     */
    private double expected() {
        if (density >= WATER) {
            return Flip3.WALL * cell + hull.hy;                     // it sinks to the water's floor
        }
        double draft = density / WATER * 2 * hull.hy;
        double floor = (n - 3) * cell * (n - 3) * cell;
        return surface() + draft * 4 * hull.hx * hull.hz / floor - draft + hull.hy;
    }

    private double bodyMass() {
        return density * hull.volume();
    }

    private static float[][] half(Hull h) {
        return new float[][] {{(float) h.hx}, {(float) h.hy}, {(float) h.hz}};
    }

    /** The water's surface at rest, in metres above the floor. */
    private double surface() {
        return (Flip3.WALL + depth) * cell;
    }

    private static int[] boxParams(double h) {
        return Boxes.params(h, 0, -G, 0, WIDTH, WIDTH, WIDTH);
    }

    private int[] waterParams() {
        double fall = fall();
        return Flip3.params(dt, 0, -G / cell, 0, 25 * fall * fall, 1, 0, cohesion);
    }

    /**
     * The water at rest: {@link #PPC} particles a cell, jittered, filling the box to {@link #DEPTH}; then as many empty
     * slots, in the middle of the box, as no water is at rest.
     */
    private float[][] particles() {
        int inside = n - 3;
        float[][] at = new float[3][2 * particles];
        for (int a = 0; a < 3; a++) {
            java.util.Arrays.fill(at[a], particles, 2 * particles, (n - 1) / 2f);
        }
        Random random = new Random(1);
        int p = 0;
        for (int layer = 0; layer < inside; layer++) {
            for (int row = 0; row < depth; row++) {
                for (int col = 0; col < inside; col++) {
                    for (int s = 0; s < PPC; s++, p++) {
                        at[0][p] = Flip3.WALL + col + octant(s, 0, random);
                        at[1][p] = Flip3.WALL + row + octant(s, 1, random);
                        at[2][p] = Flip3.WALL + layer + octant(s, 2, random);
                    }
                }
            }
        }
        return at;
    }

    private float[] mass() {
        float[] m = new float[2 * particles];
        java.util.Arrays.fill(m, 0, particles, 1f / PPC);
        return m;
    }

    private static final int[] TETRAHEDRON = {0, 3, 5, 6};

    /** Where in its cell particle {@code s} of {@link #PPC} starts along {@code axis}: in its own octant, jittered. */
    private static float octant(int s, int axis, Random random) {
        // Four a cell take every other octant, a tetrahedron's, so each axis has two below its middle and two above:
        // the first four octants would leave the top half of every cell empty along z.
        int o = PPC == 4 ? TETRAHEDRON[s] : s;
        return (((o >> axis) & 1) + 0.25f + 0.5f * random.nextFloat()) / 2;
    }

    /** After the lane has stopped: the keepers, the simulations, the feeds, then the context. */
    @Override
    public void close() {
        if (waterKeeper != null) {
            waterKeeper.close();
            boxKeeper.close();
            caustics.close();
        }
        if (water != null) {
            water.close();
            box.close();
            generations.values().forEach(Feed::close);
            boxFeed.close();
        }
        if (context != null) {
            context.close();
        }
    }
}
