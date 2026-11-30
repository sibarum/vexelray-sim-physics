package dev.vexelray.sim.fluid.gui;

import dev.supirvast.vastir.core.Function;
import dev.supirvast.vulkan.Vk;
import dev.supirvast.vulkan.VulkanDevice;
import dev.vexelray.engine.FrameContext;
import dev.vexelray.engine.RenderTechnique;
import dev.vexelray.engine.TechniqueBinding;
import dev.vexelray.engine.TechniqueContext;
import dev.vexelray.engine.vulkan.VulkanTechniqueContext;
import dev.vexelray.sim.core.gui.Orbit;
import dev.vexelray.surface.Surface;
import dev.vexelray.technique.sdf.MarchSettings;
import dev.vexelray.technique.sdf.SdfComposer;
import dev.vexelray.technique.sdf.SdfScene;
import dev.vexelray.vulkan.present.DrawCommands;
import dev.vexelray.vulkan.present.GraphicsPipeline;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.util.List;

/**
 * Three-dimensional water, marched as a surface straight from a step's grid of node masses kept in a device-written
 * feed (sim-core-gui's {@code FeedKeeper}): the surface is where the grid crosses half a node of rest fluid
 * ({@link FluidField}). A technique, so the host calls it (vexelray-gui's {@code TechniqueView}) on the thread that
 * records frames: it binds the feed's slot the frame shows as {@link #GRID}, which the frame waits for inside the GPU,
 * so nothing ever waits for physics.
 *
 * <p>The camera is an {@link Orbit} of a box two units across, which something on the same thread turns. One a
 * simulation: the grid's size is built into the shader, as the feed's size is fixed.
 */
public final class SurfaceTechnique implements RenderTechnique {

    /** The binding the grid is read from: a storage buffer, filled from the feed. */
    public static final String GRID = "grid";

    /** The binding {@link Surroundings} read from, if the technique has them: a storage buffer, filled from a feed. */
    public static final String SURROUNDINGS = "surroundings";

    /** Where {@link Surroundings#trace} must read its buffer: set 0, this binding. */
    public static final int SURROUNDINGS_BINDING = 1;

    /**
     * What the water's rays meet past its surface, drawn by another technique in the same view: the reflected ray what
     * the water mirrors, the refracted one what shows through it, dimmed and tinted by the water it crosses on the way.
     * Without them the water reflects a sky of its own and shows a backdrop through it.
     *
     * @param trace {@code vec4 trace(vec3 from, vec3 along)}: the colour seen along a ray, as that technique would draw
     *              it, and how far along it, or at least {@code 1e20} for nothing; in the march's units, where the box is
     *              two across about the origin. It reads a storage buffer at {@link #SURROUNDINGS_BINDING}, which the
     *              host binds as {@link #SURROUNDINGS}
     * @param sunX  toward the light that technique is lit by, unit length, so that the water's glints agree with it
     * @param ambient the share of a body's light that technique gives it from everywhere, the rest being the sun's by
     *                the cosine: what the water takes to light a body under it with its own light instead
     */
    public record Surroundings(Function trace, double sunX, double sunY, double sunZ, double ambient) {
    }

    /** The water: a clear blue the key light has something to shade, against a dark sky. */
    private static final Surface.Rgb WATER = new Surface.Rgb(0.25, 0.5, 0.9);

    /**
     * The march's settings for a grid whose field is a bounded-gradient estimate of distance, not a true one.
     *
     * <p>{@code maxStep} is large because the only large value the field takes is the box's, which <em>is</em> a
     * true distance and safe to leap on; the water's own term is scaled to a fraction of a node, so no step inside
     * the box is anywhere near it. {@code steps} is what a ray has to cross the box's empty part at the small steps the
     * water's term takes there, from any side ({@link #stepsFor}). The far plane is past the farthest the eye goes plus
     * the box's diagonal, with room.
     */
    static final MarchSettings MARCH = new MarchSettings(256, 1.0, 60, 0.0004, 0.0, 0.03, 0.004);

    /** The iso fraction the surface is marched at. */
    private static final double ISO = 0.5;

    /**
     * What a feed's slots hold, for the march to be built against: a grid of {@code nx × ny × nz} node masses, index
     * {@code (k·ny + j)·nx + i}, and the mass of a node of rest fluid, the surface being where the grid crosses half of
     * it. With {@code light} above zero, each slot also holds the light the surface gathers on the pool's floor
     * after the grid, {@code light × light} texels a colour ({@link Caustics}), which the lining shows; and with
     * {@code bubbles} above zero, that many bubbles' slots after that ({@link Bubbles}), which
     * {@link BubbleTechnique} draws; and with {@code spray} above zero, that many parcels of thrown water after those
     * ({@link Spray}), which {@link SprayTechnique} draws. Both are kept only with the light.
     */
    public record Grid(int nx, int ny, int nz, double restMass, int light, int bubbles, int spray) {

        public Grid {
            if ((bubbles > 0 || spray > 0) && light <= 0) {
                throw new IllegalArgumentException("bubbles and spray are kept after the light, so they need the light");
            }
        }

        /** A grid kept with its light and bubbles, and no spray. */
        public Grid(int nx, int ny, int nz, double restMass, int light, int bubbles) {
            this(nx, ny, nz, restMass, light, bubbles, 0);
        }

        /** A grid kept with its light and no bubbles. */
        public Grid(int nx, int ny, int nz, double restMass, int light) {
            this(nx, ny, nz, restMass, light, 0, 0);
        }

        /** A grid kept alone: the floor lit evenly. */
        public Grid(int nx, int ny, int nz, double restMass) {
            this(nx, ny, nz, restMass, 0, 0, 0);
        }

        /** The words a step of this grid takes. */
        public int words() {
            return light > 0 ? sprayOffset() + Spray.words(spray) : nx * ny * nz;
        }

        /** Where in a step the spray's words begin: after the light and the bubbles. */
        int sprayOffset() {
            return Caustics.words(nx, ny, nz, light) + Bubbles.words(bubbles, nx * nz);
        }
    }

    /**
     * Steps for a ray to cross the box's empty part along its longest path, the main diagonal, {@code 2√3} units in a box
     * two across. In empty air the field's step is {@code SAFETY × ISO} of a node and a node is {@code 2/(n−1)}, so a
     * finer grid takes smaller steps over the same distance. With a tenth to spare for the rays that then creep to the
     * surface.
     */
    static int stepsFor(int nodes) {
        double diagonal = 2 * Math.sqrt(3);
        double step = FluidField.SAFETY * ISO * FluidField.cell(nodes, nodes, nodes);
        return Math.max(MARCH.steps(), (int) Math.ceil(1.1 * diagonal / step));
    }

    private final Grid grid;
    private final Orbit orbit;
    private final Surroundings around;
    private final SdfScene scene;
    private final int pushBytes;
    private GraphicsPipeline pipeline;
    private DrawCommands commands;
    private Arena arena;
    private MemorySegment push;

    public SurfaceTechnique(Grid grid, Orbit orbit) {
        this(grid, orbit, SdfScene.of(new Surface.Sphere(0, 0, 0, 1)).focalLength());
    }

    /**
     * As above, through a lens of {@code focalLength}: the distance from the eye to the image plane, in the units of a
     * picture half a unit high. Another technique in the same view that traces its own rays through a lens of its own
     * must have this one's, or the two pictures will not line up.
     */
    public SurfaceTechnique(Grid grid, Orbit orbit, double focalLength) {
        this(grid, orbit, focalLength, null);
    }

    /**
     * As above, its rays meeting {@code around} past the surface, drawn by another technique in the same view through the
     * same lens: what it mirrors, and what shows through it.
     */
    public SurfaceTechnique(Grid grid, Orbit orbit, double focalLength, Surroundings around) {
        this.around = around;
        this.grid = grid;
        this.orbit = orbit;
        int longest = Math.max(grid.nx(), Math.max(grid.ny(), grid.nz()));
        SdfScene base = SdfScene.of(new Surface.Sphere(0, 0, 0, 1)).withAlbedo(WATER)
                .withMarch(MARCH.withSteps(stepsFor(longest)));
        this.scene = new SdfScene(base.surface(), base.shading(), base.march(), base.albedo(), base.sky(), focalLength,
                base.nearPlane());
        this.pushBytes = SdfComposer.pushBytes(scene);
    }

    /**
     * The near plane of the depth this march writes, in its own units, where the box is two across: what another
     * technique that is to occlude it per pixel writes its depth against (vexelray's {@code ClipDepth}).
     */
    public double depthNear() {
        return scene.clipDepth().near();
    }

    /** The far plane of the depth this march writes; see {@link #depthNear}. */
    public double depthFar() {
        return scene.clipDepth().far();
    }

    /**
     * Toward the light the water is lit by when it has no {@link Surroundings}, unit length, {@code y} up: what the
     * light on its floor is to be traced from ({@link Caustics#run}).
     */
    public static double[] sun() {
        return WaterShading.sun();
    }

    /** The sky the march draws against: what a view of it is cleared to. */
    public static Surface.Rgb sky() {
        return SdfScene.of(new Surface.Sphere(0, 0, 0, 1)).sky();
    }

    @Override
    public List<TechniqueBinding> bindings() {
        return around == null ? List.of(TechniqueBinding.buffer(GRID))
                : List.of(TechniqueBinding.buffer(GRID), TechniqueBinding.buffer(SURROUNDINGS));
    }

    @Override
    public void realize(TechniqueContext ctx) {
        VulkanDevice device = ((VulkanTechniqueContext) ctx).device();
        GraphicsPipeline.Config config = new GraphicsPipeline.Config(0, List.of(), new long[] {ctx.bindingLayout()},
                false, Vk.SHADER_STAGE_FRAGMENT_BIT, pushBytes, true);
        // With a depth buffer, the march's own depth is tested and written, so it and another technique occlude each
        // other per pixel; without one it composites by order alone.
        pipeline = new GraphicsPipeline(device, ctx.renderPass(), ctx.width(), ctx.height(),
                FluidField.vertexSpirv(), "main",
                fragmentSpirv(), "main",
                ctx.hasDepth() ? config.withDepth(GraphicsPipeline.Config.Depth.TEST_AND_WRITE) : config);
        commands = new DrawCommands(device);
        arena = Arena.ofConfined();
        push = arena.allocate(pushBytes, Float.BYTES);
    }

    /**
     * The fragment stage it draws with: the march of its grid, lit as water, tracing its surroundings if it has them.
     * Made on each call, which {@link #realize} does once; public so that a shader can be checked without a device.
     */
    public byte[] fragmentSpirv() {
        return FluidField.fragmentSpirv(scene, grid.nx(), grid.ny(), grid.nz(), grid.restMass(), ISO, grid.light(),
                around);
    }

    @Override
    public void record(FrameContext frame) {
        Orbit.Pose eye = orbit.pose();
        double aspect = frame.height() > 0 ? (double) frame.width() / frame.height() : 1;
        byte[] camera = SdfComposer.pushConstantBytes(scene, eye.x(), eye.y(), eye.z(), eye.yaw(), eye.pitch(), aspect,
                SdfComposer.paramBlock(scene));
        MemorySegment.copy(camera, 0, push, ValueLayout.JAVA_BYTE, 0, pushBytes);
        commands.bindPipeline(frame.commandBuffer(), pipeline);
        commands.bindDescriptorSet(frame.commandBuffer(), pipeline, bindingSet(), frame.bindings());
        commands.pushFragment(frame.commandBuffer(), pipeline, push, pushBytes);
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
        return "SurfaceTechnique[" + grid.nx() + "x" + grid.ny() + "x" + grid.nz() + "]";
    }
}
