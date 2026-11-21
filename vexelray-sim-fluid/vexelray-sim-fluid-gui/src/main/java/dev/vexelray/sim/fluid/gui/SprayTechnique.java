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
import static dev.supirvast.vastir.build.Body.component;
import static dev.supirvast.vastir.build.Body.div;
import static dev.supirvast.vastir.build.Body.eq;
import static dev.supirvast.vastir.build.Body.f;
import static dev.supirvast.vastir.build.Body.gt;
import static dev.supirvast.vastir.build.Body.i;
import static dev.supirvast.vastir.build.Body.input;
import static dev.supirvast.vastir.build.Body.load;
import static dev.supirvast.vastir.build.Body.lt;
import static dev.supirvast.vastir.build.Body.max;
import static dev.supirvast.vastir.build.Body.mod;
import static dev.supirvast.vastir.build.Body.mul;
import static dev.supirvast.vastir.build.Body.neg;
import static dev.supirvast.vastir.build.Body.not;
import static dev.supirvast.vastir.build.Body.or;
import static dev.supirvast.vastir.build.Body.pushed;
import static dev.supirvast.vastir.build.Body.sqrt;
import static dev.supirvast.vastir.build.Body.sub;
import static dev.supirvast.vastir.build.Body.toInt;
import static dev.supirvast.vastir.build.Body.v;
import static dev.supirvast.vastir.build.Body.vec3;
import static dev.supirvast.vastir.build.Body.vec4;

/**
 * The spray a step keeps after its light ({@link Spray}), drawn as drops: each a small ball facing the eye, white and
 * diffuse, lit by the same sun as what is around it, and partly see-through ({@link #OPACITY}), blended over the rest
 * of the view. In the same view as {@link SurfaceTechnique} and through the same lens, so the two line up, and the water
 * and the box hide a drop behind them per pixel through the view's depth. Drawn last of the view's techniques.
 *
 * <p>A drop is two triangles, six vertices, made in the vertex stage from the vertex's index alone: the drop's place
 * is read from the feed's slot, where the step left it, so nothing is uploaded. Slots past the step's number of drops
 * are folded to a point and draw nothing. The fragment stage rounds the square into a disc and writes the depth of the
 * ball's front there, so a drop half in the water shows half; a fragment outside the disc writes the far plane, which
 * the depth test refuses, so it draws nothing.
 *
 * <p>The window's: made, realised, recorded and closed on the thread that records frames, as any technique is.
 */
public final class SprayTechnique implements RenderTechnique {

    /** The binding the feed is read from: the same feed {@link SurfaceTechnique#GRID} reads. */
    public static final String GRID = "grid";

    /** A drop's radius, in node spacings: about a particle's own size, since a particle is an eighth of a cell. */
    public static final double RADIUS = 0.3;

    /** The share of a drop's light that comes from everywhere; the rest is the sun's by the cosine. */
    private static final double AMBIENT = 0.45;

    /**
     * How much light a drop stops through its middle. A drop stands for a centimetre of water broken into spray, which
     * scatters what reaches it every way, so it is white and diffuse, and only partly there: what is behind shows
     * through it, more toward its rim.
     */
    public static final double OPACITY = 0.7;

    /** The scattering through a drop's diameter that stops {@link #OPACITY} of the light: {@code −ln(1 − OPACITY)}. */
    private static final double SCATTER = -Math.log(1 - OPACITY);

    /** The push block: the eye, its yaw and pitch, the aspect, the focal length, then the sun in the eye's frame. */
    private static final int PUSH_FLOATS = 12;
    private static final int PUSH_BYTES = PUSH_FLOATS * Float.BYTES;

    private final SurfaceTechnique.Grid grid;
    private final Orbit orbit;
    private final double focalLength;
    private final double near;
    private final double far;
    private final double[] sun;
    private final double radius;
    private GraphicsPipeline pipeline;
    private DrawCommands commands;
    private Arena arena;
    private MemorySegment push;

    /**
     * @param grid        what the feed's slots hold, which must keep spray ({@link SurfaceTechnique.Grid#spray})
     * @param orbit       the eye, as the water's technique has it
     * @param focalLength the lens, as the water's technique has it
     * @param near        the near plane of the view's depth, the water's ({@link SurfaceTechnique#depthNear})
     * @param far         its far plane ({@link SurfaceTechnique#depthFar})
     * @param sun         toward the light, unit length, {@code y} up, as what is around the water is lit
     */
    public SprayTechnique(SurfaceTechnique.Grid grid, Orbit orbit, double focalLength, double near, double far,
                          double[] sun) {
        if (grid.spray() <= 0) {
            throw new IllegalArgumentException("the feed keeps no spray to draw");
        }
        this.grid = grid;
        this.orbit = orbit;
        this.focalLength = focalLength;
        this.near = near;
        this.far = far;
        this.sun = sun.clone();
        this.radius = RADIUS * FluidField.cell(grid.nx(), grid.ny(), grid.nz());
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
        // Blended over what is drawn, so drawn after it; tested against the depth but not writing it, so drops behind
        // one another blend in any order instead of the nearer hiding the farther.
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
        double[] s = toEye(sun, eye.yaw(), eye.pitch());
        float[] words = {(float) eye.x(), (float) eye.y(), (float) eye.z(), (float) eye.yaw(), (float) eye.pitch(),
                (float) aspect, (float) focalLength, (float) s[0], (float) s[1], (float) s[2], 0, 0};
        MemorySegment.copy(words, 0, push, ValueLayout.JAVA_FLOAT, 0, PUSH_FLOATS);
        commands.bindPipeline(frame.commandBuffer(), pipeline);
        commands.bindDescriptorSet(frame.commandBuffer(), pipeline, bindingSet(), frame.bindings());
        commands.push(frame.commandBuffer(), pipeline, Vk.SHADER_STAGE_VERTEX_BIT | Vk.SHADER_STAGE_FRAGMENT_BIT, push,
                PUSH_BYTES);
        commands.draw(frame.commandBuffer(), 6 * grid.spray());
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

    /**
     * A world direction in the eye's frame: {@code x} right, {@code y} up, {@code z} forward. The march's
     * {@code primaryRay} pitches a ray, then yaws it; this is that rotation transposed, as vexelray's
     * {@code SdfComposer.project} has it.
     */
    static double[] toEye(double[] d, double yaw, double pitch) {
        double cy = Math.cos(yaw);
        double sy = Math.sin(yaw);
        double cp = Math.cos(pitch);
        double sp = Math.sin(pitch);
        double ax = d[0] * cy - d[2] * sy;
        double az = d[0] * sy + d[2] * cy;
        return new double[] {ax, d[1] * cp + az * sp, az * cp - d[1] * sp};
    }

    private static PushConstants block() {
        List<PushConstants.Member> members = new ArrayList<>();
        for (String name : new String[] {"eyeX", "eyeY", "eyeZ", "yaw", "pitch", "aspect", "focal", "sunX", "sunY",
                "sunZ", "pad0", "pad1"}) {
            members.add(new PushConstants.Member(name, F32));
        }
        return new PushConstants(members);
    }

    private static final Type.Vector VEC4 = new Type.Vector(F32, 4);

    /** The varying a drop's vertices hand on: where in the disc ({@code x, y} in −1..1), and the drop's depth. */
    private static final int DISC_LOCATION = 0;

    /**
     * The vertex stage: the drop the vertex is of, and which corner, its centre read from the feed and turned into the
     * eye's frame, the corner put a radius out across the view, and projected through the march's pinhole.
     */
    byte[] vertexSpirv() {
        PushConstants camera = block();
        Buffer feed = new Buffer(GRID, 0, F32);
        int offset = Caustics.words(grid.nx(), grid.ny(), grid.nz(), grid.light());
        double cell = FluidField.cell(grid.nx(), grid.ny(), grid.nz());
        ClipCurve depth = new ClipCurve(near, far);
        Body b = new Body();
        LocalVar index = b.let("index", new Expr.BuiltinRead(Builtin.VERTEX_INDEX));
        LocalVar drop = b.let("drop", div(v(index), i(6)));
        LocalVar corner = b.let("corner", mod(v(index), i(6)));
        // Two triangles: (−1,−1) (1,−1) (1,1), then (−1,−1) (1,1) (−1,1).
        LocalVar cx = b.let("cx", f(-1));
        LocalVar cy = b.let("cy", f(-1));
        b.when(or(or(eq(v(corner), i(1)), eq(v(corner), i(2))), eq(v(corner), i(4))), t -> t.set(cx, f(1)));
        b.when(or(or(eq(v(corner), i(2)), eq(v(corner), i(4))), eq(v(corner), i(5))), t -> t.set(cy, f(1)));
        LocalVar count = b.let("count", toInt(load(feed, i(offset))));
        LocalVar base = b.let("base", add(i(offset + Spray.HEADER), mul(v(drop), i(Spray.DROP))));
        Expr[] world = new Expr[3];
        int[] nodes = {grid.nx(), grid.ny(), grid.nz()};
        for (int k = 0; k < 3; k++) {
            world[k] = mul(sub(load(feed, add(v(base), i(k))), f((nodes[k] - 1) / 2.0)), f(cell));
        }
        LocalVar rx = b.let("rx", sub(world[0], pushed(camera, 0)));
        LocalVar ry = b.let("ry", sub(world[1], pushed(camera, 1)));
        LocalVar rz = b.let("rz", sub(world[2], pushed(camera, 2)));
        LocalVar cyaw = b.let("cyaw", Expr.MathCall.cos(pushed(camera, 3)));
        LocalVar syaw = b.let("syaw", Expr.MathCall.sin(pushed(camera, 3)));
        LocalVar cpitch = b.let("cpitch", Expr.MathCall.cos(pushed(camera, 4)));
        LocalVar spitch = b.let("spitch", Expr.MathCall.sin(pushed(camera, 4)));
        LocalVar ax = b.let("ax", sub(mul(v(rx), v(cyaw)), mul(v(rz), v(syaw))));
        LocalVar az = b.let("az", add(mul(v(rx), v(syaw)), mul(v(rz), v(cyaw))));
        LocalVar vy = b.let("vy", add(mul(v(ry), v(cpitch)), mul(v(az), v(spitch))));
        LocalVar vz = b.let("vz", sub(mul(v(az), v(cpitch)), mul(v(ry), v(spitch))));
        LocalVar px = b.let("px", add(v(ax), mul(v(cx), f(radius))));
        LocalVar py = b.let("py", add(v(vy), mul(v(cy), f(radius))));
        // The quad at the ball's front, so the hardware's clip at the eye refuses a drop the eye is inside.
        LocalVar qz = b.let("qz", sub(v(vz), f(radius)));
        LocalVar clip = b.let("clip", new Expr.VectorConstruct(VEC4, List.of(
                div(mul(pushed(camera, 6), v(px)), pushed(camera, 5)),
                neg(mul(pushed(camera, 6), v(py))),
                depth.clipZ(v(qz)),
                v(qz))));
        // A slot past the step's drops, or a drop at or behind the near plane, is folded to one point: no area.
        b.when(or(not(lt(v(drop), v(count))), not(gt(v(qz), f(near)))),
                t -> t.set(clip, new Expr.VectorConstruct(VEC4, List.of(f(-4), f(-4), f(0.5), f(1)))));
        b.write(Builtin.POSITION, v(clip));
        b.write(InterfaceVar.output("vDisc", DISC_LOCATION, VEC4), vec4(vec3(v(cx), v(cy), v(vz)), f(0)));
        Function main = new Function("main", new Type.FunctionType(Type.VOID, List.of()), b.finish());
        return new CoreToSpirv().lower(new CoreModule().addEntryPoint(EntryPoint.of(main, ShaderStage.VERTEX)))
                .toByteArray();
    }

    /**
     * The fragment stage: the disc of the ball facing the eye, its normal from where in the disc, lit by the sun and the
     * sky, with a glint; and the depth of the ball's front there. Outside the disc, the far plane, which draws nothing.
     */
    byte[] fragmentSpirv() {
        PushConstants camera = block();
        ClipCurve depth = new ClipCurve(near, far);
        InterfaceVar disc = InterfaceVar.input("vDisc", DISC_LOCATION, VEC4);
        InterfaceVar colour = InterfaceVar.output("fragColor", 0, VEC4);
        Body b = new Body();
        LocalVar dx = b.let("dx", component(input(disc), 0));
        LocalVar dy = b.let("dy", component(input(disc), 1));
        LocalVar centre = b.let("centre", component(input(disc), 2));
        LocalVar r2 = b.let("r2", add(mul(v(dx), v(dx)), mul(v(dy), v(dy))));
        LocalVar nz = b.let("nz", sqrt(max(sub(f(1), v(r2)), f(0))));
        // The normal toward the eye is −z in the eye's frame; the sun is pushed already turned into it.
        Expr sx = pushed(camera, 7);
        Expr sy = pushed(camera, 8);
        Expr sz = pushed(camera, 9);
        LocalVar lit = b.let("lit", max(add(add(mul(v(dx), sx), mul(v(dy), sy)), mul(neg(v(nz)), sz)), f(0)));
        // Diffuse only: white, by the sky's share and the sun's cosine. The opacity is what the ball's thickness
        // there scatters, 1 − e^(−k·t), its thickness running from the whole diameter at the middle to none at the rim.
        LocalVar light = b.let("light", add(f(AMBIENT), mul(f(1 - AMBIENT), v(lit))));
        LocalVar alpha = b.let("alpha", sub(f(1), Expr.MathCall.exp(mul(f(-SCATTER), v(nz)))));
        b.write(colour, vec4(vec3(v(light), v(light), v(light)), v(alpha)));
        LocalVar z = b.let("z", f(1));
        b.when(not(gt(v(r2), f(1))), t -> t.set(z, depth.ofViewZ(sub(v(centre), mul(f(radius), v(nz))))));
        b.write(Builtin.FRAG_DEPTH, v(z));
        Function main = new Function("main", new Type.FunctionType(Type.VOID, List.of()), b.finish());
        return new CoreToSpirv().lower(new CoreModule().addEntryPoint(EntryPoint.of(main, ShaderStage.FRAGMENT)))
                .toByteArray();
    }

    /**
     * Vulkan's perspective depth between {@code near} and {@code far}, the curve vexelray's {@code ClipDepth} writes
     * down and the march writes its depth by: {@code a − b/z} for a planar view depth {@code z}, and its clip-space
     * {@code a·z − b}, which the hardware's divide by {@code w = z} turns into it.
     */
    private record ClipCurve(double near, double far) {
        double a() {
            return far / (far - near);
        }

        double b() {
            return far * near / (far - near);
        }

        Expr clipZ(Expr viewZ) {
            return sub(mul(f(a()), viewZ), f(b()));
        }

        Expr ofViewZ(Expr viewZ) {
            return sub(f(a()), div(f(b()), viewZ));
        }
    }

    @Override
    public String toString() {
        return "SprayTechnique[" + grid.spray() + " drops]";
    }
}
