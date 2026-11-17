package dev.vexelray.sim.rigid.demo;

import dev.supirvast.vastir.tools.GpuContext;
import dev.vexelray.framework.api.Component;
import dev.vexelray.framework.api.Subscribe;
import dev.vexelray.framework.core.Timer;
import dev.vexelray.gui.core.Feeds;
import dev.vexelray.gui.core.app.ComputeQueue;
import dev.vexelray.gui.core.app.DrawingQueue;
import dev.vexelray.sim.core.gui.AppCompute;
import dev.vexelray.sim.rigid.box.BoxBroad;
import dev.vexelray.sim.rigid.box.BoxDiagnostics;
import dev.vexelray.sim.rigid.box.BoxStep;
import dev.vexelray.sim.rigid.box.BoxStepper;
import dev.vexelray.sim.rigid.box.Boxes;
import dev.vexelray.sim.rigid.demo.Messages.Build;
import dev.vexelray.sim.rigid.demo.Messages.Next;
import dev.vexelray.sim.rigid.demo.Messages.Pace;
import dev.vexelray.sim.rigid.demo.Messages.Relax;
import dev.vexelray.sim.rigid.demo.Messages.Report;
import dev.vexelray.sim.rigid.demo.Messages.Showing;
import dev.vexelray.sim.rigid.demo.Messages.Shown;
import dev.vexelray.sim.rigid.gui.BoxSimulation;
import dev.vexelray.sim.rigid.gui.RigidRunner;
import dev.vexelray.sim.rigid.gui.RigidSimulation;
import dev.vexelray.sim.rigid.gui.SphereSimulation;
import dev.vexelray.sim.rigid.sphere.SphereDiagnostics;
import dev.vexelray.sim.rigid.sphere.SphereStep;
import dev.vexelray.sim.rigid.sphere.Spheres;
import sibarum.atchung.Sender;

import java.time.Duration;

/**
 * The physics, on a lane of its own: it makes the simulation, on whichever backend the user chose, runs its steps as
 * the world's time asks, and keeps each finished step in a device-written feed for the picture ({@link RigidRunner}).
 *
 * <h2>The frame never waits for it</h2>
 *
 * Nothing here is on the GUI thread, and nothing the GUI thread does waits for anything here. A step's copy into the
 * feed signals the feed's timeline, and the window lands the slot only once the GPU has reached it; a slow step means
 * the picture keeps showing the last one, and the world's time slows instead of the frame rate falling. Each new
 * simulation brings a new feed, sent to {@link Screen} as {@link Shown}; once it says it draws that one
 * ({@link Showing}), the feeds before it are closed.
 *
 * <h2>The world's time</h2>
 *
 * The world steps on a fixed 60 Hz grid of its own time, which runs at the playback speed against the wall's
 * ({@link Pace}). This lane keeps the grid: a step is due once the wall has passed its place on it, and when none is,
 * the {@link Timer} wakes this lane when the next one will be ({@link Next}). When steps are slower than the grid,
 * what is owed past {@link #MOST_BEHIND} is forgiven rather than run in a burst: the world slows, which is the
 * dilation the timing plan asks for, and the report says by how much.
 *
 * <h2>Backends</h2>
 *
 * The compute queue the application lent is where every feed is written, because it is on the device the picture is
 * drawn on. A simulation runs there too, or on the integrated GPU, or on the CPU; from those, each step comes to the
 * feed through the host, and what that costs is a reading.
 */
@Component(lane = "physics")
public final class Physics implements AutoCloseable {

    /** The world's step, in its own time. */
    static final double STEP_SECONDS = 1.0 / 60;

    private static final long STEP_NANOS = Math.round(STEP_SECONDS * 1e9);

    /** How far apart two boxes may be at a step's start and still have their contact found: 5 mm. */
    private static final double BOX_MARGIN = 0.005;

    /** Steps owed past which they are forgiven, and the world slows, rather than caught up in a burst. */
    static final int MOST_BEHIND = 2;

    /** The state is read back for the readings every this many steps: a readback is a wait, and they need not be live. */
    private static final int READ_EVERY = 10;

    /** The readings are reported every this many steps. */
    private static final int REPORT_EVERY = 6;

    private final Timer timer;
    private final Sender<Shown> shown;
    private final Sender<Report> report;
    private final GpuContext context;
    private final RigidRunner runner;
    private final String noQueue;

    /** The running simulation, and the same as one of the two kinds it is, the other null. */
    private RigidSimulation sim;
    private SphereSimulation spheres;
    private BoxSimulation boxes;
    private Scenario.State state;
    private Scenario scenario = Scenario.BIG_PILE;
    private long steps;
    private String problem = "";

    private double omega = 1;
    private boolean averaged = true;
    private double restitution;
    private double friction;
    private double rolling;

    /** The world's grid: a step every {@code period} wall nanoseconds, counted from {@code anchor}. */
    private long period = STEP_NANOS;
    private boolean paused;
    private long anchor = System.nanoTime();
    private long since;
    private long forgiven;
    /** When the next step comes due, as the timer was last asked to say; zero when it was not asked. */
    private long woken;
    /** The dilation's window: steps and wall time since the last report. */
    private long windowSteps;
    private long windowStart = System.nanoTime();
    private double dilation = 1;

    private double simulated;
    private double stepMillis;
    private double gpuMillis;
    private double handBackMillis;
    private double rounds;
    private double waits;
    private long unlisted;
    private boolean read;
    private double overlap;
    private double kinetic;
    private double rotational;
    private double fastest;
    private boolean broken;
    private BoxStepperReport boxStep = BoxStepperReport.NONE;

    /** What the last box step's contacts took, as values. */
    private record BoxStepperReport(int touching, int points, int rounds) {
        static final BoxStepperReport NONE = new BoxStepperReport(0, 0, 0);
    }

    public Physics(ComputeQueue queue, Feeds feeds, Timer timer, Sender<Shown> shown, Sender<Report> report) {
        this.timer = timer;
        this.shown = shown;
        this.report = report;
        GpuContext own = AppCompute.on(queue).orElse(null);
        if (own != null) {
            this.context = own;
            this.runner = new RigidRunner(own, feeds, queue);
        } else {
            // No queue of its own (llvmpipe has one family; so do some GPUs): the physics runs on the CPU, and only
            // the submissions of its steps' copies into the feed go to the queue that draws, from the thread that
            // draws. Everything else, the context included, stays here.
            DrawingQueue drawing = queue.drawingQueue().orElse(null);
            this.context = drawing == null ? null : AppCompute.on(drawing);
            this.runner = context == null ? null
                    : RigidRunner.onDrawingQueue(context, feeds, queue, drawing::run);
        }
        this.noQueue = context == null
                ? "No queue that computes on this GPU (" + queue.why() + "), so there is no physics to draw." : "";
        if (context == null) {
            report.send(Report.waiting(scenario, noQueue));
        }
    }

    /** A simulation of a new shape, or on another backend, made here; the world waits while it is. */
    @Subscribe(capacity = 8)
    public void build(Build b) {
        if (runner == null) {
            return;
        }
        boolean carry = b.carry() && spheres != null && b.scenario() == scenario && !scenario.boxes();
        Scenario.State from = carry ? current() : b.scenario().start();
        scenario = b.scenario();
        omega = b.omega();
        averaged = b.averaged();
        restitution = b.restitution();
        friction = b.friction();
        rolling = b.rolling();
        report.send(Report.waiting(scenario, ""));
        RigidRunner.Backend backend = b.backend();
        try {
            install(from, b, backend);
            problem = "";
        } catch (IllegalStateException none) {
            // No such device here: say so, and run where the picture is instead, or, beside the queue that draws, on
            // the CPU.
            RigidRunner.Backend instead = runner.onDrawingQueue() ? RigidRunner.Backend.CPU : RigidRunner.Backend.QUEUE;
            problem = backend.label + " is not here (" + none.getMessage() + "), so this runs on "
                    + (instead == RigidRunner.Backend.CPU ? "the CPU." : "this GPU.");
            install(from, b, instead);
        }
        state = from;
        if (!carry) {
            simulated = 0;
        }
        read = false;
        boxStep = BoxStepperReport.NONE;
        stepMillis = gpuMillis = handBackMillis = rounds = waits = 0;
        unlisted = 0;
        forgiven = 0;
        rebase();                       // the steps owed while it was made are not this one's to run
        RigidRunner.Generation g = runner.generation();
        shown.send(new Shown(g.generation(), g.feed(), g.shape(), g.bodies(), from.extent[0], from.extent[1],
                from.extent[2]));
        report();
        step(new Next());
    }

    @Subscribe
    public void relax(Relax r) {
        omega = r.omega();
        averaged = r.averaged();
        restitution = r.restitution();
        friction = r.friction();
        rolling = r.rolling();
        if (spheres != null) {
            spheres.params(params(spheres.substeps(), state));
        } else if (boxes != null) {
            boxes.params(boxParams(boxes.substeps(), state));
        }
    }

    /** A new speed, or a pause: the grid starts again from now, so nothing is owed for the time before. */
    @Subscribe
    public void pace(Pace p) {
        period = Math.max(1, STEP_NANOS * p.den() / p.num());
        paused = p.paused();
        rebase();
        if (sim != null) {
            report();
            step(new Next());
        }
    }

    /** The picture draws {@code s}'s generation now: the feeds before it are closed. */
    @Subscribe
    public void showing(Showing s) {
        if (runner != null) {
            runner.shown(s.generation());
        }
    }

    /**
     * One step, if the world's grid says one is due, and the next asked for: at once if another is due, else by the
     * timer when it will be. One a delivery, so the lane's other mail, a new build say, is read between them.
     */
    @Subscribe
    public void step(Next n) {
        if (sim == null || paused) {
            return;
        }
        long now = System.nanoTime();
        long owed = (now - anchor) / period - since;
        if (owed > MOST_BEHIND) {
            forgiven += owed - MOST_BEHIND;
            anchor += (owed - MOST_BEHIND) * period;
            owed = MOST_BEHIND;
        }
        if (owed >= 1) {
            run();
            since++;
            windowSteps++;
            if (steps % REPORT_EVERY == 0) {
                report();
            }
        }
        long due = anchor + (since + 1) * period;
        long wait = due - System.nanoTime();
        if (wait <= 0) {
            // Another is due already: by the timer too, a nanosecond on, so it comes after the lane's other mail and
            // starts a chain of its own. Sent from here, a catch-up of steps would be one chain, which the bus stops as
            // a loop.
            timer.after(Duration.ofNanos(1), Messages.NEXT_TOPIC, new Next());
        } else if (due != woken) {
            woken = due;
            timer.after(Duration.ofNanos(wait), Messages.NEXT_TOPIC, new Next());
        }
    }

    /** One step, kept for the picture. */
    private void run() {
        RigidRunner.Kept kept = runner.step();
        steps++;
        simulated += STEP_SECONDS;
        stepMillis = average(stepMillis, kept.step().wallNanos() / 1e6);
        gpuMillis = average(gpuMillis, kept.step().gpuNanos() / 1e6);
        handBackMillis = average(handBackMillis, kept.handBackNanos() / 1e6);
        rounds = average(rounds, kept.step().solve().rounds());
        waits = average(waits, kept.step().solve().waits());
        unlisted += kept.step().solve().unlisted();
        if (boxes != null) {
            BoxStepper.Report last = boxes.last();
            boxStep = new BoxStepperReport(last.touching(), last.points(), last.rounds());
        }
        if (steps % READ_EVERY == 0) {
            readBack();
        }
    }

    /** The grid starts again from now. */
    private void rebase() {
        anchor = System.nanoTime();
        since = 0;
        woken = 0;
        windowSteps = 0;
        windowStart = anchor;
    }

    /** A simulation of {@code from}, spheres or boxes as it holds, made on {@code backend} and started. */
    private void install(Scenario.State from, Build b, RigidRunner.Backend backend) {
        if (from.boxes) {
            double widest = 0;
            for (int k = 0; k < from.n; k++) {
                widest = Math.max(widest, Math.sqrt(from.half[0][k] * from.half[0][k] + from.half[1][k] * from.half[1][k]
                        + from.half[2][k] * from.half[2][k]));
            }
            BoxStep step = new BoxStep(from.n, b.substeps(), Boxes.WALL_PASSES, false,
                    BoxBroad.grid(from.extent[0], from.extent[1], from.extent[2], widest, BOX_MARGIN));
            sim = null;
            spheres = null;
            boxes = runner.install(step, backend, s -> s.start(from.x, from.y, from.z, from.u, from.v,
                    from.w, from.spin, from.q, from.half, from.shape, from.im, boxParams(b.substeps(), from)));
            sim = boxes;
        } else {
            SphereStep step = new SphereStep(from.n, b.substeps(), b.iterations(), from.grid(), b.solve());
            sim = null;
            boxes = null;
            spheres = runner.install(step, backend, s -> s.start(from.x, from.y, from.z, from.u,
                    from.v, from.w, from.r, from.im, params(b.substeps(), from)));
            sim = spheres;
        }
    }

    /** The state read back for the readings: a wait, so only every {@link #READ_EVERY} steps. */
    private void readBack() {
        read = true;
        if (spheres != null) {
            float[][] now = spheres.state();
            SphereDiagnostics d = SphereDiagnostics.of(now[0], now[1], now[2], now[3], now[4], now[5], now[6], now[7],
                    now[8], state.r, state.im, state.gravity, state.extent[0], state.extent[1], state.extent[2]);
            overlap = d.maxOverlap();
            kinetic = d.kinetic();
            rotational = d.rotational();
            fastest = d.maxSpeed();
            broken = d.broken();
            return;
        }
        float[][] now = boxes.state();
        BoxDiagnostics d = BoxDiagnostics.of(now[0], now[1], now[2], now[3], now[4], now[5],
                new float[][] {now[6], now[7], now[8]}, new float[][] {now[9], now[10], now[11], now[12]},
                state.half, state.shape, state.im);
        overlap = 0;
        kinetic = d.kinetic();
        rotational = d.rotational();
        fastest = 0;
        broken = false;
        for (int k = 0; k < state.n; k++) {
            double speed = Math.sqrt(now[3][k] * now[3][k] + now[4][k] * now[4][k] + now[5][k] * now[5][k]);
            broken |= !Double.isFinite(speed);
            fastest = Math.max(fastest, speed);
        }
    }

    private static double average(double was, double now) {
        return was == 0 ? now : 0.9 * was + 0.1 * now;
    }

    private void report() {
        long now = System.nanoTime();
        if (paused) {
            dilation = 1;
        } else if (now - windowStart > period) {
            dilation = Math.min(1, windowSteps * (double) period / (now - windowStart));
        }
        windowSteps = 0;
        windowStart = now;
        boolean box = boxes != null;
        report.send(new Report(scenario, false, sim.bodies(), box ? boxes.substeps() : spheres.substeps(),
                box ? 1 : spheres.iterations(), simulated, read, overlap, kinetic, rotational, fastest, broken,
                stepMillis, gpuMillis, handBackMillis, sim.where(), box ? SphereStep.Solve.JACOBI : spheres.solve(),
                rounds, waits, unlisted, boxStep.touching(), boxStep.points(), boxStep.rounds(), dilation, forgiven,
                period, problem));
    }

    /** The running simulation's state now, as a start for one of another shape. */
    private Scenario.State current() {
        float[][] now = spheres.state();
        Scenario.State s = new Scenario.State(state.n, state.extent[0], state.extent[1], state.extent[2]);
        System.arraycopy(now[0], 0, s.x, 0, s.n);
        System.arraycopy(now[1], 0, s.y, 0, s.n);
        System.arraycopy(now[2], 0, s.z, 0, s.n);
        System.arraycopy(now[3], 0, s.u, 0, s.n);
        System.arraycopy(now[4], 0, s.v, 0, s.n);
        System.arraycopy(now[5], 0, s.w, 0, s.n);
        System.arraycopy(state.r, 0, s.r, 0, s.n);
        System.arraycopy(state.im, 0, s.im, 0, s.n);
        return s;
    }

    /** Boxes' parameters: the friction control as both coefficients, and the rolling control for balls among them. */
    private int[] boxParams(int substeps, Scenario.State s) {
        return Boxes.params(STEP_SECONDS / substeps, 0, s.gravity, 0, s.extent[0], s.extent[1], s.extent[2], friction,
                friction, BOX_MARGIN, rolling);
    }

    private int[] params(int substeps, Scenario.State s) {
        return Spheres.params(STEP_SECONDS / substeps, 0, s.gravity, 0, s.extent[0], s.extent[1], s.extent[2], omega,
                averaged, restitution, friction, friction, rolling);
    }

    /** After the lane has stopped: every simulation and feed, then the context. The application closes the device. */
    @Override
    public void close() {
        if (runner != null) {
            runner.close();
        }
        if (context != null) {
            context.close();   // no submission: off the thread that draws, like everything but the copies
        }
    }
}
