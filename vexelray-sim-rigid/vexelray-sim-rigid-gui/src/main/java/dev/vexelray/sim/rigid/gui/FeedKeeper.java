package dev.vexelray.sim.rigid.gui;

import dev.supirvast.vastir.build.Body;
import dev.supirvast.vastir.tools.Accelerator;
import dev.supirvast.vastir.tools.Completion;
import dev.supirvast.vastir.tools.DispatchSequence;
import dev.supirvast.vastir.tools.GpuContext;
import dev.supirvast.vastir.tools.KernelColumn;
import dev.supirvast.vastir.tools.KernelHandle;
import dev.supirvast.vastir.tools.KernelSpec;
import dev.supirvast.vastir.tools.ResidentBuffer;
import dev.vexelray.gui.core.Feed;
import dev.vexelray.sim.rigid.sphere.Spheres;

import java.util.List;

/**
 * A simulation's steps kept in a device-written {@link Feed} (vexelray-gui's {@code Feeds.buffers}), on the device the
 * picture is drawn on: each step its {@code shown} copied into a slot the feed lends, the feed's timeline signalled
 * when the copy is done, and the slot handed over at once, at submission. The window lands it once the GPU has reached
 * that value, and a technique reads it where it is ({@link RigidTechnique}); nothing waits for anything.
 *
 * <p>The feed's buffers and its timeline are the feed's: borrowed here ({@code Accelerator.borrow},
 * {@code borrowTimeline}), never freed here. Where the simulation runs decides how a step gets to the copy:
 *
 * <ul>
 *   <li><b>Beside it</b> ({@link #beside}): the simulation computes on the picture's device, so the copy is from its
 *       {@code shown}. Nothing crosses the bus.</li>
 *   <li><b>Elsewhere</b> ({@link #on}): on another GPU, or on the CPU. A step's {@code shown} is read back to the host
 *       and written here, into mapped memory where it is ({@link #take}), then copied into the slot. That round trip is
 *       what running elsewhere costs, and it is measured.</li>
 * </ul>
 *
 * <p>The stepping thread's, as the simulation is. Only {@link #keep} submits, so where the picture's queue is the one
 * that draws, that is the one call the thread that draws has to make.
 */
public final class FeedKeeper implements AutoCloseable {

    private final Accelerator accelerator;
    private final boolean ownsAccelerator;
    private final Feed feed;
    private final int words;
    /** What a slot is copied from: the simulation's {@code shown}, or the buffer the host writes it into. */
    private final ResidentBuffer source;
    private final ResidentBuffer incoming;
    /** Each slot's buffer, borrowed from the feed, and the copy into it: made the first time the slot is taken. */
    private final ResidentBuffer[] slots;
    private final DispatchSequence[] keeps;
    private final KernelHandle keeper;
    private final GpuContext.Timeline timeline;
    /** The last copy submitted: awaited before the host writes {@code incoming} again, and before closing. */
    private Completion last;

    private FeedKeeper(Accelerator accelerator, boolean ownsAccelerator, Feed feed, int words, ResidentBuffer shown) {
        if (!feed.deviceWritten()) {
            throw new IllegalArgumentException("a step is kept in a feed written on the device (Feeds.buffers): " + feed);
        }
        if (feed.bytes() < (long) words * Float.BYTES) {
            throw new IllegalArgumentException("a step of " + words + " words does not fit " + feed);
        }
        this.accelerator = accelerator;
        this.ownsAccelerator = ownsAccelerator;
        this.feed = feed;
        this.words = words;
        // Mapped, so a step is written where it is (poke): no staging, no submission, and nothing for the queue.
        this.incoming = shown == null ? accelerator.allocateReadout(Body.F32, words) : null;
        this.source = shown != null ? shown : incoming;
        this.keeper = accelerator.register(new KernelSpec(Spheres.keep(), List.of(
                KernelColumn.output("shown", 0, Spheres.KEEP_BUFFERS.get(0).element()).withLength(words),
                KernelColumn.output("slot", 1, Spheres.KEEP_BUFFERS.get(1).element()).withLength(words)))
                .withWorkgroupSize(Spheres.WORKGROUP)).orElseThrow();
        this.timeline = accelerator.borrowTimeline(feed.timeline());
        this.slots = new ResidentBuffer[feed.slots()];
        this.keeps = new DispatchSequence[feed.slots()];
    }

    /** Keeps {@code sim}'s steps in {@code feed}, on the device it computes on. {@code sim} must be on a GPU. */
    public static FeedKeeper beside(RigidSimulation sim, Feed feed) {
        if (sim.shown() == null) {
            throw new IllegalArgumentException("a simulation on the CPU has no device to keep its steps beside; "
                    + "use FeedKeeper.on the device the picture is drawn on");
        }
        return new FeedKeeper(sim.accelerator(), false, feed, sim.shownWords(), sim.shown());
    }

    /**
     * Keeps {@code sim}'s steps in {@code feed} on {@code render}, the device the picture is drawn on, for {@code sim},
     * which runs anywhere else: each step is handed through the host.
     */
    public static FeedKeeper on(GpuContext render, RigidSimulation sim, Feed feed) {
        return new FeedKeeper(Accelerator.on(render), true, feed, sim.shownWords(), null);
    }

    /** The bytes a feed for {@code sim}'s steps needs a slot. */
    public static long bytes(RigidSimulation sim) {
        return (long) sim.shownWords() * Float.BYTES;
    }

    /** Whether a step gets here through the host, as it does from another device or the CPU. */
    public boolean throughHost() {
        return incoming != null;
    }

    /**
     * From another device or the CPU, {@code sim}'s last step read back and written here, ready for {@link #keep} to
     * copy; beside it, nothing. No submission; it waits for the last copy, which still reads what it overwrites.
     */
    public void take(RigidSimulation sim) {
        if (incoming != null) {
            if (last != null) {
                last.await();
            }
            incoming.poke(sim.readShown());
        }
    }

    /**
     * The step last {@linkplain #take taken} kept in a free slot of the feed, signalling the feed's timeline once the
     * copy is there, and the slot handed over at once, stamped {@code stamp}: one submission, and no wait. Wherever
     * submitting to this device's queue is allowed.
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
            slots[slot] = accelerator.borrow(Body.F32, words, feed.buffer(slot));
            keeps[slot] = accelerator.sequence().dispatch(keeper, List.of(source, slots[slot]), words).build();
        }
        long value = feed.signal(slot);
        last = keeps[slot].run(List.of(), List.of(timeline.at(value)));
        feed.handOver(slot, stamp);
        return true;
    }

    /**
     * Waits for the last copy, then lets go of the feed's buffers and timeline and frees what is this keeper's own. The
     * feed is left open, for the picture to go on showing what was kept until it moves on; before the simulation.
     */
    @Override
    public void close() {
        if (last != null) {
            last.await();
        }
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
}
