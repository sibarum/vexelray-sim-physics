package dev.vexelray.sim.rigid.gui;

import org.junit.jupiter.api.Test;

import java.util.ArrayDeque;
import java.util.Queue;
import java.util.concurrent.atomic.AtomicReference;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;

/** The picture's shaders are made off the drawing thread, once a shape, and the frame is told when they are ready. */
class FragmentShadersTest {

    @Test
    void aShaderIsNotReadyUntilItIsMadeAndIsMadeOnce() {
        Queue<Runnable> pending = new ArrayDeque<>();
        FragmentShaders shaders = new FragmentShaders(pending::add, FragmentShaders::generate);
        shaders.request(ShownRing.Shape.SPHERES);
        assertNull(shaders.ready(ShownRing.Shape.SPHERES), "nothing has run the generation yet");
        shaders.request(ShownRing.Shape.SPHERES);
        assertEquals(1, pending.size(), "a shape asked for twice is made once");
        pending.poll().run();
        assertArrayEquals(SphereShader.fragmentSpirv(), shaders.ready(ShownRing.Shape.SPHERES));

        assertNull(shaders.ready(ShownRing.Shape.BOXES), "reading a shape nobody asked for asks for it");
        assertEquals(1, pending.size());
        pending.poll().run();
        assertArrayEquals(BoxShader.fragmentSpirv(), shaders.ready(ShownRing.Shape.BOXES));
    }

    @Test
    void theDefaultMakesItOnAnotherThread() throws Exception {
        AtomicReference<Thread> maker = new AtomicReference<>();
        FragmentShaders shaders = new FragmentShaders();
        // The real executor, with a generator that notes where it ran.
        FragmentShaders noting = new FragmentShaders(
                task -> Thread.ofPlatform().daemon().start(task),
                shape -> {
                    maker.set(Thread.currentThread());
                    return FragmentShaders.generate(shape);
                });
        long deadline = System.nanoTime() + 30_000_000_000L;
        byte[] spirv;
        while ((spirv = noting.ready(ShownRing.Shape.SPHERES)) == null && System.nanoTime() < deadline) {
            Thread.sleep(5);
        }
        assertNotNull(spirv);
        assertNotEquals(Thread.currentThread(), maker.get());
        byte[] made;
        while ((made = shaders.ready(ShownRing.Shape.BOXES)) == null && System.nanoTime() < deadline) {
            Thread.sleep(5);
        }
        assertArrayEquals(BoxShader.fragmentSpirv(), made);
    }

    @Test
    void aGenerationThatFailedThrowsOnTheDrawingThread() {
        Queue<Runnable> pending = new ArrayDeque<>();
        FragmentShaders shaders = new FragmentShaders(pending::add, shape -> {
            throw new IllegalStateException("no shader");
        });
        assertNull(shaders.ready(ShownRing.Shape.SPHERES));
        pending.poll().run();
        assertEquals("no shader",
                assertThrows(IllegalStateException.class, () -> shaders.ready(ShownRing.Shape.SPHERES)).getMessage());
    }
}
