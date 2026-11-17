package dev.vexelray.sim.core.gui;

import dev.supirvast.vastir.build.Body;
import dev.supirvast.vastir.tools.Accelerator;
import dev.supirvast.vastir.tools.GpuContext;
import dev.supirvast.vastir.tools.ResidentBuffer;
import dev.vexelray.gui.core.Feed;
import dev.vexelray.gui.core.Gui;
import dev.vexelray.gui.core.app.ComputeQueue;
import dev.vexelray.gui.core.app.GuiApp;
import dev.vexelray.gui.harness.HarnessApp;
import dev.vexelray.os.WindowConfig;
import org.junit.jupiter.api.Test;

import java.util.concurrent.CompletableFuture;
import java.util.concurrent.TimeUnit;
import java.util.function.Supplier;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * Steps kept in a running window's device-written feed, on the compute queue it lends: a kept slot holds the buffer as
 * it was, the feed's timeline reaches the value the slot was given, and writing the buffer again leaves a kept slot
 * alone. Beside the simulation and through the host alike. A real window, cloaked under a background run; skipped
 * where the device has no compute-only family.
 */
class FeedKeeperTest {

    private static final int WORDS = 1000;

    @Test
    void keptStepsAreTheBufferAsItWasAndSignalTheFeedsTimeline() throws Exception {
        Gui gui = new Gui();
        try (HarnessApp harness = HarnessApp.start(gui, WindowConfig.of("feed keeper", 160, 120),
                GuiApp.Compute.OWN_QUEUE)) {
            ComputeQueue lent = onLoop(harness, () -> harness.app().lendComputeQueue());
            assumeTrue(lent.available(), lent.why());
            GpuContext render = onLoop(harness, () -> AppCompute.on(lent).orElseThrow());
            int[] first = new int[WORDS];
            int[] second = new int[WORDS];
            for (int k = 0; k < WORDS; k++) {
                first[k] = Float.floatToRawIntBits(k * 0.5f);
                second[k] = Float.floatToRawIntBits(-k);
            }
            Feed beside = harness.app().feeds().buffers(3, FeedKeeper.bytes(WORDS), lent);
            Feed throughHost = harness.app().feeds().buffers(3, FeedKeeper.bytes(WORDS), lent);
            try (Accelerator accelerator = Accelerator.on(render);
                 ResidentBuffer source = accelerator.allocate(Body.F32, WORDS)) {
                try (FeedKeeper keeper = FeedKeeper.beside(accelerator, source, beside)) {
                    assertFalse(keeper.throughHost());
                    assertThrows(IllegalStateException.class, () -> keeper.take(first));
                    source.write(first);
                    assertTrue(keeper.keep(1));
                    source.write(second);
                    assertTrue(keeper.keep(2));
                    keeper.await();
                    assertKept(accelerator, beside, first, second);
                }
                try (FeedKeeper keeper = FeedKeeper.on(render, WORDS, throughHost)) {
                    assertTrue(keeper.throughHost());
                    keeper.take(first);
                    assertTrue(keeper.keep(1));
                    keeper.take(second);
                    assertTrue(keeper.keep(2));
                    keeper.await();
                    assertKept(accelerator, throughHost, first, second);
                }
            }
            beside.close();
            throughHost.close();
            onLoop(harness, () -> {
                render.close();
                return null;
            });
        }
    }

    /** The feed's first two slots hold {@code first} and {@code second}, and its timeline has reached both. */
    private static void assertKept(Accelerator accelerator, Feed feed, int[] first, int[] second) {
        try (GpuContext.Timeline timeline = accelerator.borrowTimeline(feed.timeline())) {
            assertTrue(timeline.await(2, 10_000_000_000L), "the feed's timeline reaches the second slot's value");
        }
        for (int slot = 0; slot < 2; slot++) {
            try (ResidentBuffer kept = accelerator.borrow(Body.F32, WORDS, feed.deviceBuffers().buffer(slot))) {
                assertArrayEquals(slot == 0 ? first : second, kept.read(),
                        slot == 0 ? "a kept slot is not touched by the next step" : "the second step is in its slot");
            }
        }
    }

    /** Run {@code work} on the loop thread and hand back what it returned. */
    private static <T> T onLoop(HarnessApp harness, Supplier<T> work) throws Exception {
        CompletableFuture<T> done = new CompletableFuture<>();
        harness.app().post(() -> {
            try {
                done.complete(work.get());
            } catch (RuntimeException | Error e) {
                done.completeExceptionally(e);
            }
        });
        return done.get(30, TimeUnit.SECONDS);
    }
}
