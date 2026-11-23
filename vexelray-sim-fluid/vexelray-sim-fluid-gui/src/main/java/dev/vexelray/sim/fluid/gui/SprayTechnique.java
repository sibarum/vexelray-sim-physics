package dev.vexelray.sim.fluid.gui;

import dev.supirvast.vastir.build.Body;
import dev.supirvast.vastir.core.Buffer;
import dev.supirvast.vastir.core.Builtin;
import dev.supirvast.vastir.core.CoreModule;
import dev.supirvast.vastir.core.EntryPoint;
import dev.supirvast.vastir.core.Expr;
import dev.supirvast.vastir.core.Function;
import dev.supirvast.vastir.core.InterfaceVar;
import dev.supirvast.vastir.core.LocalVar;
import dev.supirvast.vastir.core.PushConstants;
import dev.supirvast.vastir.core.ShaderStage;
import dev.supirvast.vastir.lower.CoreToSpirv;
import dev.supirvast.vastir.type.Type;
import dev.supirvast.vulkan.Vk;
import dev.supirvast.vulkan.VulkanDevice;
import dev.vexelray.engine.FrameContext;
import dev.vexelray.engine.RenderTechnique;
import dev.vexelray.engine.TechniqueBinding;
import dev.vexelray.engine.TechniqueContext;
import dev.vexelray.engine.vulkan.VulkanTechniqueContext;
import dev.vexelray.sim.core.gui.Orbit;
import dev.vexelray.vulkan.present.DrawCommands;
import dev.vexelray.vulkan.present.GraphicsPipeline;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.util.ArrayList;
import java.util.List;

import static dev.supirvast.vastir.build.Body.F32;
import static dev.supirvast.vastir.build.Body.add;
import static dev.supirvast.vastir.build.Body.and;
import static dev.supirvast.vastir.build.Body.component;
import static dev.supirvast.vastir.build.Body.div;
import static dev.supirvast.vastir.build.Body.eq;
import static dev.supirvast.vastir.build.Body.f;
import static dev.supirvast.vastir.build.Body.gt;
import static dev.supirvast.vastir.build.Body.i;
import static dev.supirvast.vastir.build.Body.input;
import static dev.supirvast.vastir.build.Body.load;
import static dev.supirvast.vastir.build.Body.max;
import static dev.supirvast.vastir.build.Body.min;
import static dev.supirvast.vastir.build.Body.mix;
import static dev.supirvast.vastir.build.Body.mod;
import static dev.supirvast.vastir.build.Body.mul;
import static dev.supirvast.vastir.build.Body.neg;
import static dev.supirvast.vastir.build.Body.or;
import static dev.supirvast.vastir.build.Body.pushed;
import static dev.supirvast.vastir.build.Body.sqrt;
import static dev.supirvast.vastir.build.Body.sub;
import static dev.supirvast.vastir.build.Body.toFloat;
import static dev.supirvast.vastir.build.Body.v;
import static dev.supirvast.vastir.build.Body.vec3;
import static dev.supirvast.vastir.build.Body.vec4;

/**
 * The spray ({@link Spray}) drawn as what it is seen as: a fog, semi-transparent and diffuse, hiding what is behind it
 * as Beer–Lambert says and lit by the sun it scatters and the sky. Drawn as volumes are drawn without reading the
 * depth: {@link #SLICES} planes square to the eye across the grid's box, back to front, each laying its slab of spray
 * over what is already drawn ({@link Spray#slab}), and each tested against the view's depth, so a line of sight's fog
 * ends where the water's surface or the box stops it. Together the slabs are the walk along it, slab by slab.
 *
 * <p>A slice is two triangles over the part of the view the box covers, made in the vertex stage from the vertex's
 * index; the fragment stage finds the point it is at, in the grid, from where in the view and how deep. A point the
 * solid keeps the sun from is lit by the sky alone. Drawn last of the view's techniques.
 */
public final class SprayTechnique implements RenderTechnique {

    /** The binding the feed is read from: the same feed {@link SurfaceTechnique#GRID} reads. */
    public static final String GRID = "grid";

    /** Planes across the box: about a node apart at the coupled demo's grid, the spray's own detail. */
    static final int SLICES = 96;

    /**
     * How long the spray is streaked over, in seconds: an eye's or a camera's exposure, a little under a frame, so fast
     * spray shows as the streaks it is seen as.
     */
    static final double SHUTTER = 1.0 / 120;

    /** The push block: the eye, its yaw and pitch, the aspect, the focal length; the sun; the slices' depths and rect. */
    private static final int PUSH_FLOATS = 20;
    private static final int PUSH_BYTES = PUSH_FLOATS * Float.BYTES;

    private static final Type.Vector VEC4 = new Type.Vector(F32, 4);
    private static final int SLICE_LOCATION = 0;

    private final SurfaceTechnique.Grid grid;
    private final Orbit orbit;
    private final double focalLength;
    private final double near;
    private final double far;
    private final double[] sun;
    private final double cell;
    private GraphicsPipeline pipeline;
    private DrawCommands commands;
    private Arena arena;
    private MemorySegment push;

    /**
     * @param grid        what the feed's slots hold, which must keep bubbles, as the spray is kept with them
     * @param orbit       the eye, as the water's technique has it
     * @param focalLength the lens, as the water's technique has it
     * @param near        the near plane of the view's depth, the water's ({@link SurfaceTechnique#depthNear})
     * @param far         its far plane ({@link SurfaceTechnique#depthFar})
     * @param sun         toward the light, unit length, {@code y} up, as what is around the water is lit
     */
    public SprayTechnique(SurfaceTechnique.Grid grid, Orbit orbit, double focalLength, double near, double far,
                          double[] sun) {
        if (grid.bubbles() <= 0) {
            throw new IllegalArgumentException("the feed keeps no spray to draw");
        }
        this.grid = grid;
        this.orbit = orbit;
        this.focalLength = focalLength;
        this.near = near;
        this.far = far;
        this.sun = sun.clone();
        this.cell = FluidField.cell(grid.nx(), grid.ny(), grid.nz());
    }

    @Override
    public List<TechniqueBinding> bindings() {
        return List.of(TechniqueBinding.buffer(GRID));
    }

    @Override
    public void realize(TechniqueContext ctx) {
        VulkanDevice device = ((VulkanTechniqueContext) ctx).device();
        GraphicsPipeline.Config config = new GraphicsPipeline.Config(0, List.of(), new long[] {ctx.bindingLayout()},
                true, Vk.SHADER_STAGE_VERTEX_BIT | Vk.SHADER_STAGE_FRAGMENT_BIT, PUSH_BYTES, true);
        pipeline = new GraphicsPipeline(device, ctx.renderPass(), ctx.width(), ctx.height(),
                vertexSpirv(), "main", fragmentSpirv(), "main",
                ctx.hasDepth() ? config.withDepth(GraphicsPipeline.Config.Depth.TEST_ONLY) : config);
        commands = new DrawCommands(device);
        arena = Arena.ofConfined();
        push = arena.allocate(PUSH_BYTES, Float.BYTES);
    }

    @Override
    public void record(FrameContext frame) {
        Orbit.Pose eye = orbit.pose();
        double aspect = frame.height() > 0 ? (double) frame.width() / frame.height() : 1;
        float[] words = slices(eye, aspect);
        if (words == null) {
            return;
        }
        MemorySegment.copy(words, 0, push, ValueLayout.JAVA_FLOAT, 0, PUSH_FLOATS);
        commands.bindPipeline(frame.commandBuffer(), pipeline);
        commands.bindDescriptorSet(frame.commandBuffer(), pipeline, bindingSet(), frame.bindings());
        commands.push(frame.commandBuffer(), pipeline, Vk.SHADER_STAGE_VERTEX_BIT | Vk.SHADER_STAGE_FRAGMENT_BIT, push,
                PUSH_BYTES);
        commands.draw(frame.commandBuffer(), 6 * SLICES);
    }

    /**
     * The push block for the eye: the slices span the box's depths from the eye, and cover the part of the view its
     * corners do, or all of it if one is near or behind the eye. Null if the box is all behind the eye.
     */
    float[] slices(Orbit.Pose eye, double aspect) {
        int[] n = {grid.nx(), grid.ny(), grid.nz()};
        double nearest = Double.MAX_VALUE;
        double farthest = -Double.MAX_VALUE;
        double[] rect = {Double.MAX_VALUE, Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE};
        boolean close = false;
        for (int c = 0; c < 8; c++) {
            double[] r = new double[3];
            for (int k = 0; k < 3; k++) {
                double half = (n[k] - 1) * cell / 2;
                r[k] = ((c >> k & 1) == 1 ? half : -half) - new double[] {eye.x(), eye.y(), eye.z()}[k];
            }
            double[] at = BubbleTechnique.toEye(r, eye.yaw(), eye.pitch());
            nearest = Math.min(nearest, at[2]);
            farthest = Math.max(farthest, at[2]);
            if (at[2] < 2 * near) {
                close = true;
            } else {
                double x = focalLength * at[0] / (aspect * at[2]);
                double y = -focalLength * at[1] / at[2];
                rect[0] = Math.min(rect[0], x);
                rect[1] = Math.min(rect[1], y);
                rect[2] = Math.max(rect[2], x);
                rect[3] = Math.max(rect[3], y);
            }
        }
        farthest = Math.min(farthest, far * 0.999);
        nearest = Math.max(nearest, near * 1.01);
        if (farthest <= nearest) {
            return null;
        }
        if (close) {
            rect = new double[] {-1, -1, 1, 1};
        }
        for (int k = 0; k < 4; k++) {
            rect[k] = Math.max(-1, Math.min(1, rect[k]));
        }
        return new float[] {(float) eye.x(), (float) eye.y(), (float) eye.z(), (float) eye.yaw(), (float) eye.pitch(),
                (float) aspect, (float) focalLength, (float) sun[0], (float) sun[1], (float) sun[2], (float) farthest,
                (float) nearest, SLICES, (float) rect[0], (float) rect[1], (float) rect[2], (float) rect[3], 0, 0, 0};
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

    private static PushConstants block() {
        List<PushConstants.Member> members = new ArrayList<>();
        for (String name : new String[] {"eyeX", "eyeY", "eyeZ", "yaw", "pitch", "aspect", "focal", "sunX", "sunY",
                "sunZ", "farthest", "nearest", "slices", "left", "top", "right", "bottom", "pad0", "pad1", "pad2"}) {
            members.add(new PushConstants.Member(name, F32));
        }
        return new PushConstants(members);
    }

    /** Where the spray's nodes begin in the feed. */
    private int fog() {
        return Caustics.words(grid.nx(), grid.ny(), grid.nz(), grid.light())
                + Bubbles.words(grid.bubbles(), grid.nx() * grid.nz()) + Spray.HEADER;
    }

    /**
     * The vertex stage: slice {@code index / 6}, from the farthest, a plane at its depth over the box's part of the
     * view; handing on where in the view, how deep, and how thick a slab it stands for.
     */
    byte[] vertexSpirv() {
        PushConstants camera = block();
        BubbleTechnique.ClipCurve depth = new BubbleTechnique.ClipCurve(near, far);
        Body b = new Body();
        LocalVar index = b.let("index", new Expr.BuiltinRead(Builtin.VERTEX_INDEX));
        LocalVar slice = b.let("slice", div(v(index), i(6)));
        LocalVar corner = b.let("corner", mod(v(index), i(6)));
        LocalVar cx = b.let("cx", f(0));
        LocalVar cy = b.let("cy", f(0));
        b.when(or(or(eq(v(corner), i(1)), eq(v(corner), i(2))), eq(v(corner), i(4))), t -> t.set(cx, f(1)));
        b.when(or(or(eq(v(corner), i(2)), eq(v(corner), i(4))), eq(v(corner), i(5))), t -> t.set(cy, f(1)));
        LocalVar thick = b.let("thick", div(sub(pushed(camera, 10), pushed(camera, 11)), pushed(camera, 12)));
        LocalVar z = b.let("z", sub(pushed(camera, 10), mul(add(toFloat(v(slice)), f(0.5)), v(thick))));
        LocalVar x = b.let("x", mix(pushed(camera, 13), pushed(camera, 15), v(cx)));
        LocalVar y = b.let("y", mix(pushed(camera, 14), pushed(camera, 16), v(cy)));
        b.write(Builtin.POSITION, new Expr.VectorConstruct(VEC4, List.of(mul(v(x), v(z)), mul(v(y), v(z)),
                depth.clipZ(v(z)), v(z))));
        b.write(InterfaceVar.output("vSlice", SLICE_LOCATION, VEC4), vec4(vec3(v(x), v(y), v(z)), v(thick)));
        Function main = new Function("main", new Type.FunctionType(Type.VOID, List.of()), b.finish());
        return new CoreToSpirv().lower(new CoreModule().addEntryPoint(EntryPoint.of(main, ShaderStage.VERTEX)))
                .toByteArray();
    }

    /**
     * The fragment stage: the point the slice is at, in the world and the grid; the line of sight through it, and the
     * slab's length along it; whether the solid keeps the sun from it; and the slab of spray there, over what is behind.
     */
    byte[] fragmentSpirv() {
        PushConstants camera = block();
        Buffer feed = new Buffer(GRID, 0, F32);
        InterfaceVar slice = InterfaceVar.input("vSlice", SLICE_LOCATION, VEC4);
        InterfaceVar colour = InterfaceVar.output("fragColor", 0, VEC4);
        int[] n = {grid.nx(), grid.ny(), grid.nz()};
        Body b = new Body();
        LocalVar z = b.let("z", component(input(slice), 2));
        LocalVar thick = b.let("thick", component(input(slice), 3));
        // In the eye's frame: x right, y up, z forward, as the march's pinhole has it.
        LocalVar ex = b.let("ex", div(mul(mul(component(input(slice), 0), pushed(camera, 5)), v(z)), pushed(camera, 6)));
        LocalVar ey = b.let("ey", div(neg(mul(component(input(slice), 1), v(z))), pushed(camera, 6)));
        // Back to the world: the eye's turn undone, pitch then yaw (BubbleTechnique.toEye, transposed).
        LocalVar cyaw = b.let("cyaw", Expr.MathCall.cos(pushed(camera, 3)));
        LocalVar syaw = b.let("syaw", Expr.MathCall.sin(pushed(camera, 3)));
        LocalVar cp = b.let("cp", Expr.MathCall.cos(pushed(camera, 4)));
        LocalVar sp = b.let("sp", Expr.MathCall.sin(pushed(camera, 4)));
        LocalVar ry = b.let("ry", sub(mul(v(ey), v(cp)), mul(v(z), v(sp))));
        LocalVar az = b.let("az", add(mul(v(ey), v(sp)), mul(v(z), v(cp))));
        LocalVar rx = b.let("rx", add(mul(v(ex), v(cyaw)), mul(v(az), v(syaw))));
        LocalVar rz = b.let("rz", add(mul(neg(v(ex)), v(syaw)), mul(v(az), v(cyaw))));
        LocalVar reach = b.let("reach", sqrt(add(add(mul(v(rx), v(rx)), mul(v(ry), v(ry))), mul(v(rz), v(rz)))));
        LocalVar[] r = {rx, ry, rz};
        // The slab's length along the line of sight, in nodes: its depth's, longer as the line leans.
        LocalVar length = b.let("length", div(mul(v(thick), div(v(reach), v(z))), f(cell)));
        // Where in its slab a pixel samples, strewn by the pixel: spray thinner than the slices are apart would
        // otherwise show as their stripes; strewn, it shows as a fine grain instead.
        LocalVar seed = b.let("seed", mul(Expr.MathCall.sin(add(mul(component(input(slice), 0), f(6494.7)),
                mul(component(input(slice), 1), f(39116.5)))), f(43758.5453)));
        LocalVar jitter = b.let("jitter", mul(sub(sub(v(seed), Body.floor(v(seed))), f(0.5)), v(length)));
        Expr[] p = new Expr[3];
        Expr[] d = new Expr[3];
        Expr[] sun = new Expr[3];
        for (int k = 0; k < 3; k++) {
            d[k] = v(b.let("d" + k, div(v(r[k]), v(reach))));
            p[k] = v(b.let("p" + k, add(add(div(add(pushed(camera, k), v(r[k])), f(cell)), f((n[k] - 1) / 2.0)),
                    mul(d[k], v(jitter)))));
            sun[k] = pushed(camera, 7 + k);
        }
        int params = Caustics.paramsOffset(grid.nx(), grid.ny(), grid.nz(), grid.light());
        Caustics.Box box = Caustics.Box.load(b, feed, params + 4);
        LocalVar lit = b.let("lit", f(1));
        b.when(and(gt(load(feed, i(params + Caustics.PARAM_WORDS - 1)), f(0.5)),
                box.hits(b, "sun", p[0], p[1], p[2], sun[0], sun[1], sun[2], f(1e6))), t -> t.set(lit, f(0)));
        Expr[] slab = Spray.slab(b, "s", feed, fog(), n[0], n[1], n[2], p, d, v(length), sun, v(lit),
                WaterShading.SUN_COLOUR, SHUTTER);
        Expr[] shown = display(b, slab);
        b.write(colour, vec4(vec3(shown[0], shown[1], shown[2]), slab[3]));
        Function main = new Function("main", new Type.FunctionType(Type.VOID, List.of()), b.finish());
        return new CoreToSpirv().lower(new CoreModule().addEntryPoint(EntryPoint.of(main, ShaderStage.FRAGMENT)))
                .toByteArray();
    }

    /** Linear light to the display, as the water's is ({@link WaterShading}): exposed, Narkowicz's ACES, then gamma. */
    private static Expr[] display(Body b, Expr[] linear) {
        Expr[] out = new Expr[3];
        for (int k = 0; k < 3; k++) {
            LocalVar x = b.let("exposed" + k, mul(max(linear[k], f(0)), f(1.1)));
            Expr numerator = mul(v(x), add(mul(v(x), f(2.51)), f(0.03)));
            Expr denominator = add(mul(v(x), add(mul(v(x), f(2.43)), f(0.59))), f(0.14));
            LocalVar mapped = b.let("mapped" + k, min(max(div(numerator, denominator), f(0)), f(1)));
            out[k] = Expr.MathCall.pow(v(mapped), f(1 / 2.2));
        }
        return out;
    }

    @Override
    public String toString() {
        return "SprayTechnique[" + SLICES + " slices]";
    }
}
