package dev.vexelray.sim.fluid.demo;

import dev.supirvast.vastir.tools.GpuContext;
import dev.vexelray.framework.api.Component;
import dev.vexelray.framework.api.Subscribe;
import dev.vexelray.framework.core.Timer;
import dev.vexelray.gui.core.Feed;
import dev.vexelray.gui.core.Feeds;
import dev.vexelray.gui.core.app.ComputeQueue;
import dev.vexelray.gui.core.app.DrawingQueue;
import dev.vexelray.sim.core.gui.AppCompute;
import dev.vexelray.sim.core.gui.FeedKeeper;
import dev.vexelray.sim.fluid.demo.Messages.Clock;
import dev.vexelray.sim.fluid.demo.Messages.Kind;
import dev.vexelray.sim.fluid.demo.Messages.Lines;
import dev.vexelray.sim.fluid.demo.Messages.Look;
import dev.vexelray.sim.fluid.demo.Messages.Next;
import dev.vexelray.sim.fluid.demo.Messages.Report;
import dev.vexelray.sim.fluid.demo.Messages.Showing;
import dev.vexelray.sim.fluid.demo.Messages.Shown;
import dev.vexelray.sim.fluid.demo.Messages.Start;
import dev.vexelray.sim.fluid.demo.Messages.Step;
import dev.vexelray.sim.fluid.demo.Messages.Tune;
import dev.vexelray.sim.fluid.gui.FieldTechnique;
import dev.vexelray.sim.fluid.gui.Scales;
import dev.vexelray.sim.fluid.gui.View;
import sibarum.atchung.Sender;

import java.time.Duration;
import java.util.Map;
import java.util.TreeMap;

import static dev.vexelray.sim.fluid.demo.Readout.Line;

/**
 * The physics, on a lane of its own: it makes the simulations, runs their steps as the world's time asks, and keeps
 * what each step leaves in device-written feeds the window draws from, never waiting for the window, nor it for this.
 *
 * <h2>The frame never waits for it</h2>
 *
 * Nothing here is on the GUI thread, and nothing the GUI thread does waits for anything here. The three-dimensional
 * surface is the grid copied on the device into a feed of its own ({@link BoxRun}); a flat picture is read back, made
 * here, and copied into a feed of flat pictures ({@link FeedKeeper}, through the host). Either way a step's slot is
 * handed over at submission and landed once the GPU has finished it. A slow step means the window keeps showing the
 * last one, and the world's time slows instead of the frame rate falling. Each new feed goes to {@link Screen} as
 * {@link Shown}; once it says it draws that one ({@link Showing}), the feeds before it are closed.
 *
 * <h2>The world's time</h2>
 *
 * The world steps on a fixed 60 Hz grid of its own time, which runs at the playback speed against the wall's
 * ({@link Clock}). This lane keeps the grid: a step is due once the wall has passed its place on it, and when none is,
 * the {@link Timer} wakes this lane when the next one will be ({@link Next}). A world step is a sixtieth of a second of
 * the fluid's time, taken in as many of the fluid's own steps as its sound speed asks for. When those are slower than
 * the grid, what is owed past {@link #MOST_BEHIND} is forgiven rather than run in a burst: the world slows, and the
 * report says by how much.
 *
 * <h2>Starting</h2>
 *
 * A start that needs a new simulation makes it here, which takes a good part of a second while the world waits; the
 * window goes on drawing the last picture until the start's own lands. Only the newest start asked for is made.
 */
@Component(lane = "physics")
public final class Physics implements AutoCloseable {

    /** The world's step, in its own time. */
    static final double STEP_SECONDS = 1.0 / 60;

    private static final long STEP_NANOS = Math.round(STEP_SECONDS * 1e9);

    /** Steps owed past which they are forgiven, and the world slows, rather than caught up in a burst. */
    static final int MOST_BEHIND = 2;

    /** The fluid's steps in a world step are never more than this: a step this small is a mistake, not a setting. */
    private static final int MOST_SUBSTEPS = 4000;

    /**
     * While the three-dimensional surface is drawn, which needs nothing from the host, the grid is read back for the
     * readings only every this many steps: a readback is a wait, and readings need not be live.
     */
    private static final int READ_EVERY = 6;

    /** Slots in a flat pictures' feed: one shown, one waiting out the frames that showed it, one landing, one written. */
    private static final int FLAT_SLOTS = 4;

    /**
     * What a step leaves for the window.
     *
     * @param state   the flat picture's planes, or null when the surface is what is drawn and none was made
     * @param nx      its nodes across
     * @param ny      its nodes up
     * @param scales  what its colours span
     * @param dt      the fluid's step
     * @param heading what is being simulated
     * @param lines   the readout's lines physics knows
     * @param figures the same numbers, for the panel
     */
    record Observation(float[][] state, int nx, int ny, Scales scales, double dt, String heading,
                       Map<Line, String> lines, Messages.Figures figures) {
    }

    /** The fluid's steps a world step takes, for a fluid whose stable step is {@code stable} seconds: enough to fill it. */
    static int substeps(double stable) {
        return (int) Math.min(MOST_SUBSTEPS, Math.max(1, Math.ceil(STEP_SECONDS / stable * (1 - 1e-12))));
    }

    private final Timer timer;
    private final Sender<Shown> shown;
    private final Sender<Report> report;
    private final Feeds feeds;
    private final ComputeQueue writer;
    /** The application's device, on the queue lent to physics; null where none could be lent. */
    private final GpuContext context;
    /** Where the flat pictures' copies are submitted: the lent queue, or the one that draws; null where neither is. */
    private final GpuContext picturing;
    private final DrawingQueue drawing;
    private final FlatRun flat;
    private final BoxRun box;

    /** The flat pictures' feeds not yet closed, by id; the newest is written. */
    private final TreeMap<Long, Feed> flatFeeds = new TreeMap<>();
    private FeedKeeper flatKeeper;
    private long flatId;
    private int flatNx;
    private int flatNy;
    /** The surface's feed last told to the window. */
    private long surfaceShown;

    private Scenario scenario;
    private Look look = new Look(View.DEPTH, View.DEPTH, false, true);
    private long steps;
    private double stepMs;
    private Report last = Report.waiting(null);

    /** The world's grid: a step every {@code period} wall nanoseconds, counted from {@code anchor}. */
    private long period = STEP_NANOS;
    private boolean paused;
    private long anchor = System.nanoTime();
    private long since;
    /** When the next step comes due, as the timer was last asked to say; zero when it was not asked. */
    private long woken;
    /** The keeping up's window: steps and wall time since it was last measured. */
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
        // Without a queue of its own the simulations run on a device of theirs, and the flat pictures' copies go to the
        // queue that draws, submitted from the thread that draws.
        this.drawing = context == null ? queue.drawingQueue().orElse(null) : null;
        this.picturing = context != null ? context : drawing != null ? AppCompute.on(drawing) : null;
        this.flat = new FlatRun(context);
        this.box = new BoxRun(context, feeds, queue);
    }

    /** A scenario from its first step: the newest asked for, since a start superseded before it is made is no use. */
    @Subscribe
    public void start(Start s) {
        last = new Report(last.scenario(), s.scenario(), last.heading(), last.lines(), last.figures(), last.scales(),
                last.keepingUp(), last.stepEveryMs());
        report.send(last);
        if (s.scenario().dimensions() == 3) {
            box.start(s.scenario(), s.tuning(), s.pace());
        } else {
            box.leave();
            flat.start(s.scenario(), s.tuning(), s.pace());
        }
        scenario = s.scenario();
        steps = 0;
        stepMs = 0;
        rebase();                       // the steps owed while it was made are not this one's to run
        tellSurface();
        publish(true);
        step(new Next());
    }

    /** The running scenario's knobs and pace, from the next step on; a change for another scenario is not its. */
    @Subscribe
    public void tune(Tune t) {
        if (scenario == null || t.scenario() != scenario) {
            return;
        }
        if (scenario.dimensions() == 3) {
            box.tune(t.tuning(), t.pace());
        } else {
            flat.tune(t.tuning(), t.pace());
        }
    }

    /**
     * What the picture needs, from the next step on. Held, the picture is made again now, so it changes at once: the
     * flat one from the state as it stands, and the surface from that state kept again.
     */
    @Subscribe
    public void look(Look l) {
        look = l;
        if (scenario != null && paused) {
            if (scenario.dimensions() == 3) {
                box.keepAgain();
            }
            publish(true);
        }
    }

    /** A new speed, or a pause: the grid starts again from now, so nothing is owed for the time before. */
    @Subscribe
    public void clock(Clock c) {
        period = Math.max(1, Math.round(STEP_NANOS / c.speed()));
        paused = c.paused();
        rebase();
        if (scenario != null) {
            step(new Next());
        }
    }

    /** One step, asked for while the world is held. */
    @Subscribe(capacity = 8)
    public void single(Step s) {
        if (scenario != null) {
            worldStep();
        }
    }

    /** The window draws feed {@code s} now: the feeds of its kind before it are closed. */
    @Subscribe
    public void showing(Showing s) {
        if (s.kind() == Kind.SURFACE) {
            box.shown(s.id());
            return;
        }
        Map<Long, Feed> older = flatFeeds.headMap(s.id(), false);
        for (Feed feed : older.values()) {
            feed.close();
        }
        older.clear();
    }

    /**
     * One step, if the world's grid says one is due, and the next asked for: by the timer, at once if another is due,
     * else when it will be. One a delivery, so the lane's other mail, a new start say, is read between them.
     */
    @Subscribe
    public void step(Next n) {
        if (scenario == null || paused) {
            return;
        }
        long now = System.nanoTime();
        long owed = (now - anchor) / period - since;
        if (owed > MOST_BEHIND) {
            anchor += (owed - MOST_BEHIND) * period;
            owed = MOST_BEHIND;
        }
        if (owed >= 1) {
            worldStep();
            since++;
            windowSteps++;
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

    /** The grid starts again from now. */
    private void rebase() {
        anchor = System.nanoTime();
        since = 0;
        woken = 0;
        windowSteps = 0;
        windowStart = anchor;
    }

    /** A sixtieth of a second of the fluid's time, and what it leaves kept for the window; what that took, timed. */
    private void worldStep() {
        long start = System.nanoTime();
        if (scenario.dimensions() == 3) {
            box.step();
        } else {
            flat.step();
        }
        steps++;
        publish(false);
        double ms = (System.nanoTime() - start) / 1e6;
        stepMs = stepMs == 0 ? ms : 0.9 * stepMs + 0.1 * ms;
    }

    /** A new surface feed, if the running simulation brought one, told to the window. */
    private void tellSurface() {
        BoxRun.Generation g = scenario.dimensions() == 3 ? box.generation() : null;
        if (g != null && g.id() != surfaceShown) {
            surfaceShown = g.id();
            shown.send(new Shown(Kind.SURFACE, g.id(), g.feed(), g.grid().nx(), g.grid().ny(), g.grid().nz(),
                    g.grid().restMass(), g.grid().light()));
        }
    }

    /**
     * The flat picture and the readings, for the window. While the surface is drawn its feed already has the step, and
     * the readings are refreshed only now and then, unless {@code always}.
     */
    private void publish(boolean always) {
        boolean three = scenario.dimensions() == 3;
        if (three && look.surface() && box.surface() && !always && steps % READ_EVERY != 0) {
            return;
        }
        Observation o = three ? box.observe(look, stepMs) : flat.observe(look, stepMs);
        if (o.state() != null) {
            keepFlat(o);
        }
        long now = System.nanoTime();
        if (paused) {
            keepingUp = 1;
        } else if (now - windowStart > 4 * period) {
            keepingUp = Math.min(1, windowSteps * (double) period / (now - windowStart));
            windowSteps = 0;
            windowStart = now;
        }
        last = new Report(scenario, null, o.heading(), Lines.of(o.lines()), o.figures(),
                o.scales().stepped(o.dt(), 1, 1), keepingUp, period / 1e6);
        report.send(last);
    }

    /** {@code o}'s planes, kept in the flat pictures' feed: a new feed when the grid's size is new. */
    private void keepFlat(Observation o) {
        if (picturing == null) {
            return;
        }
        if (flatKeeper == null || o.nx() != flatNx || o.ny() != flatNy) {
            if (flatKeeper != null) {
                flatKeeper.close();
            }
            int words = FieldTechnique.words(o.nx(), o.ny());
            Feed feed = feeds.buffers(FLAT_SLOTS, FeedKeeper.bytes(words), writer);
            flatKeeper = FeedKeeper.on(picturing, words, feed);
            flatNx = o.nx();
            flatNy = o.ny();
            flatId++;
            flatFeeds.put(flatId, feed);
            shown.send(new Shown(Kind.FLAT, flatId, feed, o.nx(), o.ny(), 1, 0, 0));
        }
        float[][] s = o.state();
        flatKeeper.take(FieldTechnique.pack(s[0], s[1], s[2], s[3], s[4], o.nx(), o.ny()));
        FeedKeeper keeper = flatKeeper;
        if (drawing != null) {
            drawing.run(() -> keeper.keep(System.nanoTime()));
        } else {
            keeper.keep(System.nanoTime());
        }
    }

    /** After the lane has stopped: every simulation and feed, then the context. The application closes the device. */
    @Override
    public void close() {
        box.close();
        flat.close();
        if (flatKeeper != null) {
            flatKeeper.close();
        }
        for (Feed feed : flatFeeds.values()) {
            feed.close();
        }
        if (picturing != null) {
            picturing.close();
        }
    }
}
