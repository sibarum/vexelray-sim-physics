package dev.vexelray.sim.rigid.gui;

import dev.supirvast.vastir.tools.GpuContext;
import dev.vexelray.gui.core.Feed;
import dev.vexelray.gui.core.Feeds;
import dev.vexelray.gui.core.app.ComputeQueue;
import dev.vexelray.sim.core.gui.FeedKeeper;
import dev.vexelray.sim.rigid.box.BoxStep;
import dev.vexelray.sim.rigid.sphere.SphereStep;

import java.util.Map;
import java.util.TreeMap;
import java.util.function.Consumer;
import java.util.function.Function;
import java.util.function.Supplier;

/**
 * The stepping thread's side of a picture: a simulation on whichever backend was asked for, its steps kept in a
 * device-written {@link Feed} on the device the picture is drawn on ({@link FeedKeeper}), a feed a simulation. One
 * thread, the one that steps; nothing here is the frame's.
 *
 * <h2>Generations</h2>
 *
 * Each {@link #install} starts a generation: a new simulation, and a new feed sized for its steps, which the picture
 * binds in a technique of its own. The simulation before it is freed at once, but its feed is kept, so the picture goes
 * on showing its last step until it has a step of the new one; the picture says when it has ({@link #shown}), and the
 * feeds before that are closed then. vexelray-gui frees a closed feed's buffers once no frame reads them.
 *
 * <h2>Backends</h2>
 *
 * <ul>
 *   <li>{@link Backend#QUEUE}: on the picture's own device, on its compute queue. A step is kept by a copy on the GPU.</li>
 *   <li>{@link Backend#INTEGRATED}: on the integrated GPU, a device of its own, whose steps come to the picture through
 *       the host.</li>
 *   <li>{@link Backend#CPU}: through Truffle, on the host, whose steps are already there to be written over.</li>
 * </ul>
 *
 * The same passes run on each, which is what lets one be measured against another.
 */
public final class RigidRunner implements AutoCloseable {

    /** Slots in a feed: one shown, one waiting out the frames that showed it, one landing, one being written. */
    public static final int SLOTS = 4;

    /** Where a simulation runs. */
    public enum Backend {
        QUEUE("This GPU"),
        INTEGRATED("Integrated GPU"),
        CPU("CPU (Truffle)");

        public final String label;

        Backend(String label) {
            this.label = label;
        }
    }

    /**
     * A step, kept.
     *
     * @param step          what the step took
     * @param handBackNanos from the step being done to its copy into the feed submitted: nothing beside it, a read to
     *                      the host and a write to the picture's device from anywhere else
     * @param finishedNanos when it was handed over, on {@link System#nanoTime}'s clock: the stamp the feed holds
     * @param kept          whether the feed had a free slot for it; a step not kept is simply not shown
     */
    public record Kept(SphereSimulation.StepReport step, long handBackNanos, long finishedNanos, boolean kept) {
    }

    /**
     * A new generation, as the picture needs it.
     *
     * @param generation counts up from one, a simulation each
     * @param feed       where its steps are kept
     * @param shape      what its slots hold
     * @param bodies     how many bodies
     */
    public record Generation(long generation, Feed feed, Shape shape, int bodies) {
    }

    /**
     * Where work on the picture's queue is submitted from. With a queue of its own, that is whichever thread runs the
     * simulation; with the queue that draws, it is only the thread that draws, which orders it with the frames by
     * submission, as every submission there is ordered. Only the copy's submission is handed over
     * ({@link FeedKeeper#keep}): making the keeper, writing a step into it and freeing it stay on the stepping thread,
     * which is waiting meanwhile, so the context is never used from two threads at once.
     */
    @FunctionalInterface
    public interface PictureQueue {
        /** Run {@code work} where submitting to the picture's queue is allowed, and return once it has run. */
        void run(Runnable work);

        /** Any thread may submit: a queue of the simulation's own. */
        PictureQueue OWN = Runnable::run;
    }

    private final GpuContext render;
    private final Feeds feeds;
    private final ComputeQueue writer;
    private final PictureQueue pictureQueue;
    private final boolean drawingQueue;
    /** Each generation's feed not yet closed, by generation. */
    private final TreeMap<Long, Feed> feedsOf = new TreeMap<>();
    private GpuContext integrated;
    private RigidSimulation sim;
    private FeedKeeper keeper;
    private Generation current;
    private long generation;

    /**
     * @param render the picture's device, on the queue this thread was lent: where every feed is written, and where
     *               {@link Backend#QUEUE} simulations run
     * @param feeds  where the feeds are made: the application's
     * @param writer the queue lent to this thread, which writes the feeds
     */
    public RigidRunner(GpuContext render, Feeds feeds, ComputeQueue writer) {
        this(render, feeds, writer, PictureQueue.OWN, false);
    }

    /**
     * On the queue that draws, where the application lent no queue of its own: {@code render} submits to it, so only
     * {@code pictureQueue} may, and only to keep the steps. A simulation cannot run its kernels there from its own
     * thread, so {@link Backend#QUEUE} is refused; the CPU and another device still run, their steps handed to the
     * picture through the host.
     */
    public static RigidRunner onDrawingQueue(GpuContext render, Feeds feeds, ComputeQueue writer,
                                             PictureQueue pictureQueue) {
        return new RigidRunner(render, feeds, writer, pictureQueue, true);
    }

    private RigidRunner(GpuContext render, Feeds feeds, ComputeQueue writer, PictureQueue pictureQueue,
                        boolean drawingQueue) {
        this.render = render;
        this.feeds = feeds;
        this.writer = writer;
        this.pictureQueue = pictureQueue;
        this.drawingQueue = drawingQueue;
    }

    /** Whether this runs beside the queue that draws, where {@link Backend#QUEUE} cannot run. */
    public boolean onDrawingQueue() {
        return drawingQueue;
    }

    /**
     * A new simulation of {@code step} on {@code backend}, started by {@code start}, in a generation of its own: its
     * start kept as its first step, so the picture has something before the first step is run. Slow: every kernel is
     * lowered and compiled.
     *
     * @throws IllegalStateException if the backend has no device here, naming the devices there are
     */
    public SphereSimulation install(SphereStep step, Backend backend, Consumer<SphereSimulation> start) {
        return install(backend, start, context -> new SphereSimulation(context, step),
                () -> SphereSimulation.onCpu(step));
    }

    /** As above, for boxes. */
    public BoxSimulation install(BoxStep step, Backend backend, Consumer<BoxSimulation> start) {
        return install(backend, start, context -> new BoxSimulation(context, step),
                () -> BoxSimulation.onCpu(step));
    }

    private <S extends RigidSimulation> S install(Backend backend, Consumer<S> start, Function<GpuContext, S> onGpu,
                                                  Supplier<S> onCpu) {
        if (backend == Backend.QUEUE && drawingQueue) {
            throw new IllegalStateException("the application lent no queue of its own, and the one that draws takes"
                    + " work only from the thread that draws");
        }
        S made = switch (backend) {
            case QUEUE -> onGpu.apply(render);
            case INTEGRATED -> onGpu.apply(integrated());
            case CPU -> onCpu.get();
        };
        Feed feed = null;
        FeedKeeper madeKeeper;
        try {
            start.accept(made);
            feed = feeds.buffers(SLOTS, FeedKeeper.bytes(made.shownWords()), writer);
            madeKeeper = backend == Backend.QUEUE ? FeedKeeper.beside(made.accelerator(), made.shown(), feed)
                    : FeedKeeper.on(render, made.shownWords(), feed);
        } catch (RuntimeException | Error e) {
            if (feed != null) {
                feed.close();
            }
            made.close();
            throw e;
        }
        freeRunning();
        sim = made;
        keeper = madeKeeper;
        generation++;
        feedsOf.put(generation, feed);
        current = new Generation(generation, feed, made.shape(), made.bodies());
        keep();
        return made;
    }

    /** The integrated GPU's context, opened the first time it is asked for and kept. */
    private GpuContext integrated() {
        if (integrated == null) {
            integrated = GpuContext.open("integrated");
        }
        return integrated;
    }

    /** The running simulation, or null before the first {@link #install}. */
    public RigidSimulation sim() {
        return sim;
    }

    /** The running generation, for the picture to bind; null before the first {@link #install}. */
    public Generation generation() {
        return current;
    }

    /** One step of the running simulation, waited for, and kept in its feed for the picture. */
    public Kept step() {
        SphereSimulation.StepReport report = sim.stepAndWait();
        long done = System.nanoTime();
        long[] handed = new long[1];
        boolean kept = keep(handed);
        return new Kept(report, handed[0] - done, handed[0], kept);
    }

    private void keep() {
        keep(new long[1]);
    }

    /** The running simulation's last step into its feed: written here, submitted where the picture's queue takes it. */
    private boolean keep(long[] handed) {
        if (keeper.throughHost()) {
            keeper.take(sim.readShown());
        }
        boolean[] kept = new boolean[1];
        pictureQueue.run(() -> {
            handed[0] = System.nanoTime();
            kept[0] = keeper.keep(handed[0]);
        });
        return kept[0];
    }

    /**
     * The picture shows generation {@code shown} now: every feed before it is closed, since nothing will show it again.
     * The stepping thread's, told by whoever draws.
     */
    public void shown(long shown) {
        Map<Long, Feed> older = feedsOf.headMap(shown, false);
        for (Feed feed : older.values()) {
            feed.close();
        }
        older.clear();
    }

    /** The running simulation and its keeper, once its copies are done; not its feed, which the picture may show. */
    private void freeRunning() {
        if (keeper != null) {
            keeper.close();
            keeper = null;
        }
        if (sim != null) {
            sim.close();
            sim = null;
        }
    }

    /** The running simulation, every feed, then the integrated GPU's context. The picture's device is the caller's. */
    @Override
    public void close() {
        freeRunning();
        for (Feed feed : feedsOf.values()) {
            feed.close();
        }
        feedsOf.clear();
        current = null;
        if (integrated != null) {
            integrated.close();
        }
    }
}
