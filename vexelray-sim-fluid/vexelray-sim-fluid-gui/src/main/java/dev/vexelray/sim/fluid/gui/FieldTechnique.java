package dev.vexelray.sim.fluid.gui;

import dev.supirvast.vastir.tools.Fullscreen;
import dev.supirvast.vulkan.Vk;
import dev.supirvast.vulkan.VulkanDevice;
import dev.vexelray.engine.FrameContext;
import dev.vexelray.engine.RenderTechnique;
import dev.vexelray.engine.TechniqueBinding;
import dev.vexelray.engine.TechniqueContext;
import dev.vexelray.engine.vulkan.VulkanTechniqueContext;
import dev.vexelray.gui.core.TechniqueView;
import dev.vexelray.vulkan.present.DrawCommands;
import dev.vexelray.vulkan.present.GraphicsPipeline;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.util.List;

/**
 * A flat picture of the water, one cell per block of pixels, coloured by a {@link View} ({@link FieldShader}) from a
 * step's planes kept in a device-written feed: {@code h, hu, hv}, which fluid, and the temperature, each
 * {@code nx · ny}, one after another ({@link #pack}). A technique, so the host calls it (vexelray-gui's
 * {@code TechniqueView}) on the thread that records frames; the frame waits for the slot inside the GPU.
 *
 * <p>Its numbers are the view's {@link TechniqueView.Params}, set by the view's asked half: the two views it blends
 * between and how far ({@link #FROM}, {@link #TO}, {@link #BLEND}), and what the colours span ({@link #SCALES} on,
 * in {@link Scales}' order, {@link #scales}). One a simulation: the grid's size is fixed, as its feed's is.
 */
public final class FieldTechnique implements RenderTechnique {

    /** The binding the planes are read from: a storage buffer, filled from the feed. */
    public static final String FIELD = "field";

    /** The planes a step holds. */
    public static final int PLANES = 5;

    /** Params: the view blended from, as its ordinal. */
    public static final int FROM = 0;
    /** Params: the view blended to, as its ordinal. */
    public static final int TO = 1;
    /** Params: how far from {@link #FROM} to {@link #TO}, 0 to 1. */
    public static final int BLEND = 2;
    /** Params: the first of the scales, seven of them ({@link #scales}). */
    public static final int SCALES = 3;

    private final int nx;
    private final int ny;
    private final TechniqueView.Params params;
    private GraphicsPipeline pipeline;
    private DrawCommands commands;
    private Arena arena;
    private MemorySegment push;

    public FieldTechnique(int nx, int ny, TechniqueView.Params params) {
        this.nx = nx;
        this.ny = ny;
        this.params = params;
    }

    /** The words a step of an {@code nx × ny} grid takes. */
    public static int words(int nx, int ny) {
        return PLANES * nx * ny;
    }

    /**
     * A step's planes as the feed holds them, each {@code null} for none (zeros): {@code h, hu, hv}, which fluid, and the
     * temperature, as 32-bit words.
     */
    public static int[] pack(float[] h, float[] hu, float[] hv, float[] tag, float[] temperature, int nx, int ny) {
        int cells = nx * ny;
        int[] words = new int[PLANES * cells];
        float[][] planes = {h, hu, hv, tag, temperature};
        for (int p = 0; p < PLANES; p++) {
            float[] plane = planes[p];
            if (plane == null) {
                continue;
            }
            for (int k = 0; k < cells; k++) {
                words[p * cells + k] = Float.floatToRawIntBits(plane[k]);
            }
        }
        return words;
    }

    /** {@code scales} as the seven params from {@link #SCALES} on, in the push block's order. */
    public static float scales(Scales scales, int i) {
        return (float) switch (i) {
            case 0 -> scales.g();
            case 1 -> scales.dry();
            case 2 -> scales.courantScale();
            case 3 -> scales.depth();
            case 4 -> scales.speed();
            case 5 -> scales.momentum();
            default -> scales.courantLimit();
        };
    }

    @Override
    public List<TechniqueBinding> bindings() {
        return List.of(TechniqueBinding.buffer(FIELD));
    }

    @Override
    public void realize(TechniqueContext ctx) {
        VulkanDevice device = ((VulkanTechniqueContext) ctx).device();
        pipeline = new GraphicsPipeline(device, ctx.renderPass(), ctx.width(), ctx.height(),
                Fullscreen.triangleVertexWithUvSpirv(), Fullscreen.ENTRY_POINT, FieldShader.fragmentSpirv(), "main",
                new GraphicsPipeline.Config(0, List.of(), new long[] {ctx.bindingLayout()}, false,
                        Vk.SHADER_STAGE_FRAGMENT_BIT, FieldShader.PUSH_BYTES, true));
        commands = new DrawCommands(device);
        arena = Arena.ofConfined();
        push = arena.allocate(FieldShader.PUSH_BYTES, Float.BYTES);
    }

    @Override
    public void record(FrameContext frame) {
        // viewA, viewB, blend, nx, ny, then the seven scales: FieldShader's push block.
        push.set(ValueLayout.JAVA_FLOAT, 0, params.get(FROM));
        push.set(ValueLayout.JAVA_FLOAT, 4, params.get(TO));
        push.set(ValueLayout.JAVA_FLOAT, 8, params.get(BLEND));
        push.set(ValueLayout.JAVA_FLOAT, 12, nx);
        push.set(ValueLayout.JAVA_FLOAT, 16, ny);
        for (int i = 0; i < 7; i++) {
            push.set(ValueLayout.JAVA_FLOAT, 20 + 4L * i, params.get(SCALES + i));
        }
        commands.bindPipeline(frame.commandBuffer(), pipeline);
        commands.bindDescriptorSet(frame.commandBuffer(), pipeline, bindingSet(), frame.bindings());
        commands.pushFragment(frame.commandBuffer(), pipeline, push, FieldShader.PUSH_BYTES);
        commands.draw(frame.commandBuffer(), 3);
    }

    @Override
    public void close() {
        if (pipeline != null) {
            pipeline.close();
            commands.close();
            arena.close();
            pipeline = null;
        }
    }

    @Override
    public String toString() {
        return "FieldTechnique[" + nx + "x" + ny + "]";
    }
}
