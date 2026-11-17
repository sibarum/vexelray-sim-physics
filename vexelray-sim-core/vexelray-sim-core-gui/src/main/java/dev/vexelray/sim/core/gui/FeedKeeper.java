package dev.vexelray.sim.core.gui;

import dev.supirvast.vastir.build.Body;
import dev.supirvast.vastir.core.Buffer;
import dev.supirvast.vastir.core.Expr;
import dev.supirvast.vastir.core.Function;
import dev.supirvast.vastir.core.LocalVar;
import dev.supirvast.vastir.tools.Accelerator;
import dev.supirvast.vastir.tools.Completion;
import dev.supirvast.vastir.tools.DispatchSequence;
import dev.supirvast.vastir.tools.GpuContext;
import dev.supirvast.vastir.tools.KernelColumn;
import dev.supirvast.vastir.tools.KernelHandle;
import dev.supirvast.vastir.tools.KernelSpec;
import dev.supirvast.vastir.tools.ResidentBuffer;
import dev.supirvast.vastir.type.Type;
import dev.vexelray.gui.core.Feed;

import java.util.List;

import static dev.supirvast.vastir.build.Body.F32;
import static dev.supirvast.vastir.build.Body.load;
import static dev.supirvast.vastir.build.Body.lt;
import static dev.supirvast.vastir.build.Body.v;

/**
 * A simulation's steps kept in a device-written {@link Feed} (vexelray-gui's {@code Feeds.buffers}), on the device the
 * picture is drawn on: each step a buffer of 32-bit words copied into a slot the feed lends, the feed's timeline
 * signalled when the copy is done, and the slot handed over at once, at submission. The window lands it once the GPU
 * has reached that value, and a technique reads it where it is; nothing waits for anything.
 *
 * <p>The feed's buffers and its timeline are the feed's: borrowed here (SupirVast's {@code Accelerator.borrow},
 * {@code borrowTimeline}), never freed here. Where the simulation runs decides how a step gets to the copy:
 *
 * <ul>
 *   <li><b>Beside it</b> ({@link #beside}): the simulation computes on the picture's device, so the copy is from one of
 *       its resident buffers. Nothing crosses the bus.</li>
 *   <li><b>Through the host</b> ({@link #on}): from another device, the CPU, or a picture made on the host. A step's
 *       words are written here, into mapped memory where it is ({@link #take}), then copied into the slot.</li>
 * </ul>
 *
 * <p>The stepping thread's, as the simulation is. Only {@link #keep} submits, so where the picture's queue is the one
 * that draws, that is the one call the thread that draws has to make.
 */
public final class FeedKeeper implements AutoCloseable {

    private static final int WORKGROUP = 64;
    private static final List<Buffer> BUFFERS = List.of(new Buffer("source", 0, F32), new Buffer("slot", 1, F32));

    private final Accelerator accelerator;
    private final boolean ownsAccelerator;
    private final Feed feed;
    private final int words;
    /** What a slot is copied from: the simulation's buffer, or the one the host writes into. */
    private final ResidentBuffer source;
    private final ResidentBuffer incoming;
    /** Each slot's buffer, borrowed from the feed, and the copy into it: made the first time the slot is taken. */
    private final ResidentBuffer[] slots;
    private final DispatchSequence[] keeps;
    private final KernelHandle keeper;
    private final GpuContext.Timeline timeline;
    /** The last copy submitted: awaited before the host writes {@code incoming} again, and before closing. */
    private Completion last;

    private FeedKeeper(Accelerator accelerator, boolean ownsAccelerator, Feed feed, int words, ResidentBuffer source) {
        if (!feed.deviceWritten()) {
            throw new IllegalArgumentException("a step is kept in a feed written on the device (Feeds.buffers): " + feed);
        }
        if (feed.bytes() < bytes(words)) {
            throw new IllegalArgumentException("a step of " + words + " words does not fit " + feed);
        }
        this.accelerator = accelerator;
        this.ownsAccelerator = ownsAccelerator;
        this.feed = feed;
        this.words = words;
        // Mapped, so a step is written where it is (poke): no staging, no submission, and nothing for the queue.
        this.incoming = source == null ? accelerator.allocateReadout(F32, words) : null;
        this.source = source != null ? source : incoming;
        this.keeper = accelerator.register(new KernelSpec(copy(), List.of(
                KernelColumn.output("source", 0, F32).withLength(words),
                KernelColumn.output("slot", 1, F32).withLength(words)))
                .withWorkgroupSize(WORKGROUP)).orElseThrow();
        this.timeline = accelerator.borrowTimeline(feed.timeline());
        this.slots = new ResidentBuffer[feed.slots()];
        this.keeps = new DispatchSequence[feed.slots()];
    }

    /**
     * Keeps {@code source}, a buffer of 32-bit words resident on {@code accelerator}, in {@code feed}: the simulation
     * computes on the picture's device. The accelerator is used, and not closed.
     */
    public static FeedKeeper beside(Accelerator accelerator, ResidentBuffer source, Feed feed) {
        if (!source.onDevice()) {
            throw new IllegalArgumentException("a buffer on the host has no device to keep its steps beside; "
                    + "use FeedKeeper.on the device the picture is drawn on");
        }
        return new FeedKeeper(accelerator, false, feed, source.elements(), source);
    }

    /** Keeps steps of {@code words} words, handed over by the host ({@link #take}), in {@code feed} on {@code render}. */
    public static FeedKeeper on(GpuContext render, int words, Feed feed) {
        return new FeedKeeper(Accelerator.on(render), true, feed, words, null);
    }

    /** The bytes a feed for steps of {@code words} words needs a slot. */
    public static long bytes(int words) {
        return (long) words * Float.BYTES;
    }

    /** Whether a step gets here through the host ({@link #on}). */
    public boolean throughHost() {
        return incoming != null;
    }

    /**
     * Through the host, the step's {@code words} written here, ready for {@link #keep} to copy. No submission; it waits
     * for the last copy, which still reads what it overwrites.
     *
     * @throws IllegalStateException beside the simulation, where the copy is from its own buffer
     */
    public void take(int[] stepWords) {
        if (incoming == null) {
            throw new IllegalStateException("a keeper beside its simulation copies from its buffer; nothing is taken");
        }
        if (last != null) {
            last.await();
        }
        incoming.poke(stepWords);
    }

    /**
     * The step as it stands kept in a free slot of the feed, signalling the feed's timeline once the copy is there, and
     * the slot handed over at once, stamped {@code stamp}: one submission, and no wait. Wherever submitting to this
     * device's queue is allowed.
     *
     * @return whether there was a free slot; when there was none, every one is shown or waiting to be, and this step is
     *         simply not kept: the picture shows the newer ones it has
     */
    public boolean keep(long stamp) {
        int slot = feed.take();
        if (slot < 0) {
            return false;
        }
        if (keeps[slot] == null) {
            slots[slot] = accelerator.borrow(F32, words, feed.buffer(slot));
            keeps[slot] = accelerator.sequence().dispatch(keeper, List.of(source, slots[slot]), words).build();
        }
        long value = feed.signal(slot);
        last = keeps[slot].run(List.of(), List.of(timeline.at(value)));
        feed.handOver(slot, stamp);
        return true;
    }

    /** Waits for the last copy: whatever wrote the source may write it again. */
    public void await() {
        if (last != null) {
            last.await();
        }
    }

    /**
     * Waits for the last copy, then lets go of the feed's buffers and timeline and frees what is this keeper's own. The
     * feed is left open, for the picture to go on showing what was kept until it moves on; before the simulation.
     */
    @Override
    public void close() {
        await();
        for (DispatchSequence keep : keeps) {
            if (keep != null) {
                keep.close();
            }
        }
        for (ResidentBuffer slot : slots) {
            if (slot != null) {
                slot.close();
            }
        }
        if (incoming != null) {
            incoming.close();
        }
        accelerator.release(keeper);
        timeline.close();
        if (ownsAccelerator) {
            accelerator.close();
        }
    }

    /** One invocation per word: the whole of {@code source} copied into {@code slot}. */
    static Function copy() {
        Body b = new Body();
        LocalVar k = b.let("k", new Expr.InvocationId());
        b.when(lt(v(k), new Expr.InvocationCount()),
                t -> t.store(BUFFERS.get(1), v(k), load(BUFFERS.get(0), v(k))));
        return new Function("feedKeeperCopy", new Type.FunctionType(Type.VOID, List.of()), b.finish());
    }
}
