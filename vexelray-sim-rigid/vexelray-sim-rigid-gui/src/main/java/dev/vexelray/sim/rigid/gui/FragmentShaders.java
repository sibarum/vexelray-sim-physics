package dev.vexelray.sim.rigid.gui;

import java.util.EnumMap;
import java.util.Map;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.CompletionException;
import java.util.concurrent.Executor;
import java.util.function.Function;

/**
 * The picture's fragment shaders, one a shape, generated off the drawing thread. Generating one is pure Java and slow
 * the first time (about 260 ms on a VM, the IR built and lowered to SPIR-V), so a frame that has to wait for it holds the
 * window; here it is asked for as soon as the shape is known and made on a thread of its own, and the frame draws
 * nothing new until it is ready.
 *
 * <p>Asked for and read on one thread, the drawing one; made on whatever the executor runs.
 */
final class FragmentShaders {

    private final Executor executor;
    private final Function<ShownRing.Shape, byte[]> generate;
    private final Map<ShownRing.Shape, CompletableFuture<byte[]>> made = new EnumMap<>(ShownRing.Shape.class);

    /** Each shape's shader made on a daemon thread of its own, started when the shape is first asked for. */
    FragmentShaders() {
        this(task -> Thread.ofPlatform().daemon().name("rigid-picture-spirv").start(task), FragmentShaders::generate);
    }

    FragmentShaders(Executor executor, Function<ShownRing.Shape, byte[]> generate) {
        this.executor = executor;
        this.generate = generate;
    }

    /** Starts making {@code shape}'s shader, unless it has been asked for already. */
    void request(ShownRing.Shape shape) {
        made.computeIfAbsent(shape, s -> CompletableFuture.supplyAsync(() -> generate.apply(s), executor));
    }

    /**
     * {@code shape}'s shader if it is made, asking for it if nobody has; null while it is being made. A generation that
     * failed throws here, on the drawing thread, as it would have had it been made there.
     */
    byte[] ready(ShownRing.Shape shape) {
        request(shape);
        CompletableFuture<byte[]> spirv = made.get(shape);
        if (!spirv.isDone()) {
            return null;
        }
        try {
            return spirv.join();
        } catch (CompletionException e) {
            if (e.getCause() instanceof RuntimeException cause) {
                throw cause;
            }
            if (e.getCause() instanceof Error cause) {
                throw cause;
            }
            throw e;
        }
    }

    static byte[] generate(ShownRing.Shape shape) {
        return shape == ShownRing.Shape.BOXES ? BoxShader.fragmentSpirv() : SphereShader.fragmentSpirv();
    }
}
