package dev.vexelray.sim.physics.demo;

import dev.supirvast.vastir.tools.GpuContext;
import dev.vexelray.framework.api.Component;
import dev.vexelray.framework.api.Subscribe;
import dev.vexelray.framework.core.Timer;
import dev.vexelray.gui.core.Feed;
import dev.vexelray.gui.core.Feeds;
import dev.vexelray.gui.core.app.ComputeQueue;
import dev.vexelray.sim.core.coupling.Solid;
import dev.vexelray.sim.core.gui.AppCompute;
import dev.vexelray.sim.core.gui.FeedKeeper;
import dev.vexelray.sim.fluid.gui.Caustics;
import dev.vexelray.sim.fluid.gui.ParticleSimulation3;
import dev.vexelray.sim.fluid.particle.Flip3;
import dev.vexelray.sim.physics.Coupling;
import dev.vexelray.sim.physics.demo.Messages.Clock;
import dev.vexelray.sim.physics.demo.Messages.Hull;
import dev.vexelray.sim.physics.demo.Messages.Kick;
import dev.vexelray.sim.physics.demo.Messages.Light;
import dev.vexelray.sim.physics.demo.Messages.Next;
import dev.vexelray.sim.physics.demo.Messages.Report;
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
import java.util.Random;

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

    /** Nodes along each side of the water's box, which is a metre across. */
    static final int N = 40;
    static final double CELL = 1.0 / (N - 1);
    static final double WIDTH = (N - 1) * CELL;
    private static final double G = 9.81;
    private static final double WATER = 1000;
    private static final int PPC = 8;
    /** The water's depth at rest, in cells. */
    private static final int DEPTH = 14;
    /** The box at first, before the window has said which: as {@link Screen} starts it. */
    static final Hull HULL = Hull.SLAB;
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
    private double dt;
    private int particles;
    private double density = 0.5 * WATER;
    private Hull hull = HULL;
    private double dispersion = DISPERSION;

    private boolean paused;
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
     * this lane, which takes a while; every time after, the water put back and settled, and the box let go again.
     */
    @Subscribe
    public void start(Start s) {
        if (context == null) {
            return;
        }
        density = s.density();
        hull = s.hull();
        if (water == null) {
            make();
        }
        water.load(particles(), new float[3][particles], mass(), waterParams());
        fluid.solid(Solid.resting(0, 0, 0, 0, 0, 0));                 // nothing in the water while it settles
        fluid.advance((int) Math.round(SETTLE / dt));
        fluid.load(Solid.resting(0, 0, 0, 0, 0, 0), SETTLE);          // and nothing owed to it
        // Turned about z, and raised so its lowest corner is the drop above the water.
        double a = Math.toRadians(s.tilt());
        double reach = hull.hx * Math.abs(Math.sin(a)) + hull.hy * Math.cos(a);
        box.start(new float[] {(float) (WIDTH / 2)}, new float[] {(float) (surface() + reach + s.drop())},
                new float[] {(float) (WIDTH / 2)}, new float[1], new float[1], new float[1], new float[3][1],
                new float[][] {{0}, {0}, {(float) Math.sin(a / 2)}, {(float) Math.cos(a / 2)}}, half(hull),
                new float[] {Boxes.BOX_SHAPE}, new float[] {(float) (1 / bodyMass())}, boxParams(coupling.interval()));
        // A new coupling, so its time starts again; the same simulations.
        coupling = new Coupling(fluid, new CoupledBoxes(box, Physics::boxParams), 0, EXCHANGE);
        steps = 0;
        stepMs = 0;
        keep();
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
        Solid s = box.solid(0);
        box.start(new float[] {(float) s.x()}, new float[] {(float) s.y()}, new float[] {(float) s.z()},
                new float[] {(float) (s.u() + k.du())}, new float[] {(float) (s.v() + k.dv())},
                new float[] {(float) (s.w() + k.dw())},
                new float[][] {{(float) (s.ox() + k.dox())}, {(float) (s.oy() + k.doy())}, {(float) (s.oz() + k.doz())}},
                new float[][] {{(float) s.qx()}, {(float) s.qy()}, {(float) s.qz()}, {(float) s.qw()}}, half(hull),
                new float[] {Boxes.BOX_SHAPE}, new float[] {(float) (1 / bodyMass())}, boxParams(coupling.interval()));
        if (paused) {
            report(true);
        }
    }

    /** How far the floor's light is bent apart by colour, at once, and in every step kept after. */
    @Subscribe
    public void light(Light l) {
        dispersion = l.dispersion();
        if (coupling != null) {
            keep();                                                 // so a held world shows it too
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
            keep();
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

    /** The water, the box, the coupling and the two feeds, once, told to the window. */
    private void make() {
        particles = particles()[0].length;
        water = new ParticleSimulation3(ParticleSimulation3.prepareWithSolid(context, N, N, N, particles));
        double gNodes = G / CELL;
        double fall = Math.sqrt(2 * gNodes * DEPTH);
        dt = Flip3.stableStep(5 * fall * 5 * fall, 1, 2.5 * fall, 0.3);
        fluid = new CoupledWater(water, dt, CELL, WATER, 1);
        box = new BoxSimulation(context, new BoxStep(1, 1));
        coupling = new Coupling(fluid, new CoupledBoxes(box, Physics::boxParams), 0, EXCHANGE);
        caustics = water.caustics(1, Caustics.MAP, Caustics.PHOTONS);
        waterFeed = feeds.buffers(SLOTS, FeedKeeper.bytes(caustics.words()), writer);
        waterKeeper = caustics.keeper(waterFeed);
        // The box's picture is its shown buffer; start it once so the buffer is there to keep from.
        box.start(new float[1], new float[1], new float[1], new float[1], new float[1], new float[1], new float[3][1],
                new float[][] {{0}, {0}, {0}, {1}}, half(hull),
                new float[] {Boxes.BOX_SHAPE}, new float[] {1}, boxParams(coupling.interval()));
        boxFeed = feeds.buffers(SLOTS, FeedKeeper.bytes(box.shownWords()), writer);
        boxKeeper = FeedKeeper.beside(box.accelerator(), box.shown(), boxFeed);
        shown.send(new Shown(waterFeed, boxFeed, N, caustics.map(), WIDTH));
    }

    /**
     * The water's grid with the light its surface gathers on the floor, the box shadowing it, and the box's step, each
     * in a free slot of its feed, handed over at submission.
     */
    private void keep() {
        Solid s = coupling.solid() != null ? coupling.solid() : box.solid(0);
        caustics.run(SUN[0], SUN[1], SUN[2], dispersion, s, CELL);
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
            return Flip3.WALL * CELL + hull.hy;                     // it sinks to the water's floor
        }
        double draft = density / WATER * 2 * hull.hy;
        double floor = (N - 3) * CELL * (N - 3) * CELL;
        return surface() + draft * 4 * hull.hx * hull.hz / floor - draft + hull.hy;
    }

    private double bodyMass() {
        return density * hull.volume();
    }

    private static float[][] half(Hull h) {
        return new float[][] {{(float) h.hx}, {(float) h.hy}, {(float) h.hz}};
    }

    /** The water's surface at rest, in metres above the floor. */
    private static double surface() {
        return (Flip3.WALL + DEPTH) * CELL;
    }

    private static int[] boxParams(double h) {
        return Boxes.params(h, 0, -G, 0, WIDTH, WIDTH, WIDTH);
    }

    private int[] waterParams() {
        double gNodes = G / CELL;
        double fall = Math.sqrt(2 * gNodes * DEPTH);
        return Flip3.params(dt, 0, -gNodes, 0, 25 * fall * fall, 1);
    }

    /** The water at rest: eight particles a cell, jittered, filling the box to {@link #DEPTH} cells. */
    private static float[][] particles() {
        int inside = N - 3;
        float[][] at = new float[3][inside * DEPTH * inside * PPC];
        Random random = new Random(1);
        int p = 0;
        for (int layer = 0; layer < inside; layer++) {
            for (int row = 0; row < DEPTH; row++) {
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
        float[] m = new float[particles];
        java.util.Arrays.fill(m, 1f / PPC);
        return m;
    }

    private static float octant(int s, int axis, Random random) {
        return (((s >> axis) & 1) + 0.25f + 0.5f * random.nextFloat()) / 2;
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
            waterFeed.close();
            boxFeed.close();
        }
        if (context != null) {
            context.close();
        }
    }
}
