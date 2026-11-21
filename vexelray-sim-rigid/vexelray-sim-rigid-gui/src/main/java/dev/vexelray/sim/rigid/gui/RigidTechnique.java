package dev.vexelray.sim.rigid.gui;

import dev.supirvast.vastir.core.Function;
import dev.supirvast.vastir.tools.Fullscreen;
import dev.supirvast.vulkan.Vk;
import dev.supirvast.vulkan.VulkanDevice;
import dev.vexelray.engine.FrameContext;
import dev.vexelray.engine.RenderTechnique;
import dev.vexelray.engine.TechniqueBinding;
import dev.vexelray.engine.TechniqueContext;
import dev.vexelray.engine.vulkan.VulkanTechniqueContext;
import dev.vexelray.gui.core.TechniqueView;
import dev.vexelray.sim.core.gui.Orbit;
import dev.vexelray.vulkan.present.DrawCommands;
import dev.vexelray.vulkan.present.GraphicsPipeline;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.util.List;

/**
 * Spheres or boxes, ray-traced straight from a step a simulation kept in a device-written feed ({@code FeedKeeper} (sim-core-gui)): by
 * {@link SphereShader} or {@link BoxShader}, as its {@link Shape} says, one fullscreen pass. A technique, so the host
 * calls it (vexelray-gui's {@code TechniqueView}), on the thread that records frames: it binds the feed's slot the
 * frame shows as {@link #SHOWN}, which the frame waits for inside the GPU, so nothing ever waits for physics.
 *
 * <p>Its numbers are the view's {@link TechniqueView.Params}: {@link #ALPHA}, how far between the step's last two
 * positions to show the bodies, and {@link #SQUASH}, how much a sphere is squashed by what presses it, both set by the
 * view's asked half. The camera is an {@link Orbit}, of a box scaled so its longest side is two units across and
 * centred on the origin, which something on the same thread turns; this turns it into the simulation's own
 * coordinates, in metres, where the shader works.
 *
 * <p>One a simulation: its shape, bodies and box are fixed, as its feed's size is.
 */
public final class RigidTechnique implements RenderTechnique {

    /** The binding the step is read from: a storage buffer, filled from the feed. */
    public static final String SHOWN = "shown";

    /** Params: the blend between the step's last two positions, 0 to 1. */
    public static final int ALPHA = 0;
    /** Params: how much a sphere is squashed by what presses it: 0 for not at all, 1.5 for its overlaps just closed. */
    public static final int SQUASH = 1;

    /**
     * The lens the picture is traced through, as a focal length: the distance from the eye to an image plane half a
     * unit high. A technique sharing the view, such as a fluid's march, uses the same one so the two line up.
     */
    public static final double FOCAL_LENGTH = 1 / Picture.TAN_HALF;

    /** Each shape's fragment shader, made off the drawing thread as soon as it is asked for. */
    private static final FragmentShaders SHADERS = new FragmentShaders();

    private final Shape shape;
    private final int bodies;
    private final double sx;
    private final double sy;
    private final double sz;
    private final Orbit orbit;
    private final TechniqueView.Params params;
    private GraphicsPipeline pipeline;
    private DrawCommands commands;
    private Arena arena;
    private MemorySegment push;
    /** The depth convention's {@code A} and {@code B}, as {@link #depth} sets them; zero where nothing shares the picture. */
    private double depthA;
    private double depthB;

    /**
     * @param extent the box, {@code sx, sy, sz}, in metres
     * @param params the view's numbers, made before it
     */
    public RigidTechnique(Shape shape, int bodies, double[] extent, Orbit orbit, TechniqueView.Params params) {
        this.shape = shape;
        this.bodies = bodies;
        this.sx = extent[0];
        this.sy = extent[1];
        this.sz = extent[2];
        this.orbit = orbit;
        this.params = params;
        prepare(shape);
    }

    /**
     * Starts making {@code shape}'s shader off the drawing thread, so that the first technique of it does not wait for
     * it: for a caller that knows the shape before its first step is finished. The drawing thread's.
     */
    public static void prepare(Shape shape) {
        SHADERS.request(shape);
    }

    /**
     * Writes depth in the convention another technique in the same view writes it, so that the two occlude each other
     * per pixel in a view with a depth buffer ({@code TechniqueView.depth}): vexelray's {@code ClipDepth} of
     * {@code near} and {@code far}, measured in the orbit's units, in which the box's longest side is two across. That is
     * the frame a fluid's march of the same box works in. Before the view is first drawn.
     */
    public RigidTechnique depth(double near, double far) {
        this.depthA = far / (far - near);
        this.depthB = far * near / (far - near);
        return this;
    }

    /**
     * What a ray of another shader meets in this picture, for a shader that bends rays through something drawn over it,
     * such as a fluid's surface reflecting and refracting: {@code vec4 name(vec3 from, vec3 along)}, giving the colour
     * the picture would show along that ray (the bodies, the floor or the sky, lit as here) and how far along it that
     * is, or at least {@code 1e20} for the sky. The ray and the distance are in the orbit's units, in which the box's
     * longest side is two across and centred on the origin: the frame a fluid's march of the same box works in.
     *
     * <p>It reads the bodies from a storage buffer at {@code binding} of set 0, which the host fills from the same feed
     * as this technique's {@link #SHOWN}. It shows each body where its step started, as a view whose {@link #ALPHA} stays
     * zero does. Boxes only.
     *
     * @param extent the box, {@code sx, sy, sz}, in metres
     */
    public static Function surroundings(Shape shape, String name, int binding, int bodies, double[] extent) {
        if (shape != Shape.BOXES) {
            throw new IllegalArgumentException("only boxes are traced for another shader, not " + shape);
        }
        double unit = Math.max(extent[0], Math.max(extent[1], extent[2])) / 2;
        return BoxShader.surroundings(name, binding, bodies, extent, unit,
                new double[] {extent[0] / 2, extent[1] / 2, extent[2] / 2});
    }

    /** Toward the light the picture is lit from, unit length: what a shader drawn over it lights by too. */
    public static double[] light() {
        return Picture.LIGHT.clone();
    }

    /** The share of a body's light from everywhere, the rest being {@link #light}'s by the cosine to it. */
    public static double ambient() {
        return Picture.AMBIENT;
    }

    @Override
    public List<TechniqueBinding> bindings() {
        return List.of(TechniqueBinding.buffer(SHOWN));
    }

    /** Builds the pipeline, waiting for the shape's shader if it is still being made, as it seldom is. */
    @Override
    public void realize(TechniqueContext ctx) {
        VulkanDevice device = ((VulkanTechniqueContext) ctx).device();
        GraphicsPipeline.Config config = new GraphicsPipeline.Config(0, List.of(), new long[] {ctx.bindingLayout()},
                false, Vk.SHADER_STAGE_FRAGMENT_BIT, Picture.PUSH_BYTES, true);
        pipeline = new GraphicsPipeline(device, ctx.renderPass(), ctx.width(), ctx.height(),
                Fullscreen.triangleVertexWithUvSpirv(), Fullscreen.ENTRY_POINT, SHADERS.await(shape), "main",
                ctx.hasDepth() ? config.withDepth(GraphicsPipeline.Config.Depth.TEST_AND_WRITE) : config);
        commands = new DrawCommands(device);
        arena = Arena.ofConfined();
        push = arena.allocate(Picture.PUSH_BYTES, Float.BYTES);
    }

    @Override
    public void record(FrameContext frame) {
        Orbit.Pose pose = orbit.pose();
        double scale = Math.max(sx, Math.max(sy, sz)) / 2;   // metres per orbit unit
        // Forward is from the eye to the centre. SdfComposer's camera, which Orbit's angles are written for: right is
        // (cos yaw, 0, −sin yaw), so +x is to the right looking down +z. The other sign mirrors the picture, and a drag
        // then seems to turn the wrong way.
        double fl = Math.sqrt(pose.x() * pose.x() + pose.y() * pose.y() + pose.z() * pose.z());
        double fx = -pose.x() / fl;
        double fy = -pose.y() / fl;
        double fz = -pose.z() / fl;
        double rl = Math.sqrt(fz * fz + fx * fx);
        double rx = fz / rl;
        double rz = -fx / rl;
        // up = forward × right, right's y being zero
        double ux = fy * rz;
        double uy = fz * rx - fx * rz;
        double uz = -fy * rx;
        int at = 0;
        at = put(at, sx / 2 + pose.x() * scale, sy / 2 + pose.y() * scale, sz / 2 + pose.z() * scale);
        at = put(at, rx, 0, rz);
        at = put(at, ux, uy, uz);
        at = put(at, fx, fy, fz);
        double aspect = frame.height() > 0 ? (double) frame.width() / frame.height() : 1;
        at = put(at, aspect, params.get(ALPHA), bodies);
        at = put(at, sx, sy, sz);
        push.set(ValueLayout.JAVA_FLOAT, at, params.get(SQUASH));
        put(Picture.DEPTH * Float.BYTES, depthA, depthB, 1 / scale);
        commands.bindPipeline(frame.commandBuffer(), pipeline);
        commands.bindDescriptorSet(frame.commandBuffer(), pipeline, bindingSet(), frame.bindings());
        commands.pushFragment(frame.commandBuffer(), pipeline, push, Picture.PUSH_BYTES);
        commands.draw(frame.commandBuffer(), 3);
    }

    /** Three floats at byte {@code at}; the byte after them. */
    private int put(int at, double a, double b, double c) {
        push.set(ValueLayout.JAVA_FLOAT, at, (float) a);
        push.set(ValueLayout.JAVA_FLOAT, at + 4, (float) b);
        push.set(ValueLayout.JAVA_FLOAT, at + 8, (float) c);
        return at + 12;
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
        return "RigidTechnique[" + bodies + " " + shape.name().toLowerCase(java.util.Locale.ROOT) + "]";
    }
}
