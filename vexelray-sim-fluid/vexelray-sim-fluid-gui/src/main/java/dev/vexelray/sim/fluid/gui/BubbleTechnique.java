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
import static dev.supirvast.vastir.build.Body.abs;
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
import static dev.supirvast.vastir.build.Body.lt;
import static dev.supirvast.vastir.build.Body.max;
import static dev.supirvast.vastir.build.Body.min;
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
 * The bubbles a step keeps after its light ({@link Bubbles}), drawn as what they are, thin films of water round air:
 * each a ball facing the eye at its own radius, clear through its middle, where the eye looks through two films
 * square on, and bright toward its rim, where it looks along them and they reflect the sky ({@link #CLEAR},
 * {@link #RIM}), with the sun's glint on it. Blended over the rest of the view, in the same view as
 * {@link SurfaceTechnique} and through the same lens, so the two line up; a floating bubble's centre is on the surface,
 * and the water hides its lower half per pixel through the view's depth, so it shows as the dome it is. Drawn last of
 * the view's techniques.
 *
 * <p>A bubble is two triangles, six vertices, made in the vertex stage from the vertex's index alone: its place and
 * radius are read from the feed's slot, where the step left them, so nothing is uploaded. An empty slot, of radius
 * zero, is folded to a point and draws nothing. The fragment stage rounds the square into a disc and writes the depth
 * of the ball's front there, so a bubble half in the water shows half; a fragment outside the disc writes the far plane, which
 * the depth test refuses, so it draws nothing.
 *
 * <p>The window's: made, realised, recorded and closed on the thread that records frames, as any technique is.
 */
public final class BubbleTechnique implements RenderTechnique {

    /** The binding the feed is read from: the same feed {@link SurfaceTechnique#GRID} reads. */
    public static final String GRID = "grid";

    /**
     * How much of what is behind a bubble its middle stops, looking through two films square on: a film reflects a few
     * percent each way, about water's own {@code 0.02} a face, four faces.
     */
    static final double CLEAR = 0.1;

    /** How much its rim stops, looking along the film, where it reflects nearly everything. */
    static final double RIM = 0.85;

    /** How the reflection rises toward the rim: Schlick's fifth power, softened, as a film is thinner than a ball. */
    private static final double RIM_POWER = 3;

    /** How tight the sun's glint is, a mirror's: a power of the cosine. */
    private static final double GLINT = 60;

    /**
     * How a bubble under the water is tinted, as the water between it and the eye tints what is seen through it, about
     * as the march's clear water does over a hand's depth; and how much of its reflection gets out through the surface.
     */
    static final double[] UNDER_TINT = {0.72, 0.9, 1.0};
    static final double UNDER_ALPHA = 0.8;

    /** The push block: the eye, its yaw and pitch, the aspect, the focal length, then the sun in the eye's frame. */
    private static final int PUSH_FLOATS = 12;
    private static final int PUSH_BYTES = PUSH_FLOATS * Float.BYTES;

    private final SurfaceTechnique.Grid grid;
    private final Orbit orbit;
    private final double focalLength;
    private final double near;
    private final double far;
    private final double[] sun;
    private final double cell;
    private GraphicsPipeline pipeline;
    /** The pass for the bubbles rising through the water, drawn without the depth the water's surface wrote. */
    private GraphicsPipeline under;
    private DrawCommands commands;
    private Arena arena;
    private MemorySegment push;

    /**
     * @param grid        what the feed's slots hold, which must keep bubbles ({@link SurfaceTechnique.Grid#bubbles})
     * @param orbit       the eye, as the water's technique has it
     * @param focalLength the lens, as the water's technique has it
     * @param near        the near plane of the view's depth, the water's ({@link SurfaceTechnique#depthNear})
     * @param far         its far plane ({@link SurfaceTechnique#depthFar})
     * @param sun         toward the light, unit length, {@code y} up, as what is around the water is lit
     */
    public BubbleTechnique(SurfaceTechnique.Grid grid, Orbit orbit, double focalLength, double near, double far,
                          double[] sun) {
        if (grid.bubbles() <= 0) {
            throw new IllegalArgumentException("the feed keeps no bubbles to draw");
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
        // Blended over what is drawn, so drawn after it; tested against the depth but not writing it, so drops behind
        // one another blend in any order instead of the nearer hiding the farther.
        pipeline = new GraphicsPipeline(device, ctx.renderPass(), ctx.width(), ctx.height(),
                vertexSpirv(false), "main", fragmentSpirv(false), "main",
                ctx.hasDepth() ? config.withDepth(GraphicsPipeline.Config.Depth.TEST_ONLY) : config);
        // The bubbles under the water are behind its surface's depth, so they are drawn without it, first, and hide
        // themselves behind the solid (vertexSpirv).
        under = new GraphicsPipeline(device, ctx.renderPass(), ctx.width(), ctx.height(),
                vertexSpirv(true), "main", fragmentSpirv(true), "main",
                ctx.hasDepth() ? config.withDepth(GraphicsPipeline.Config.Depth.NONE) : config);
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
        for (GraphicsPipeline pass : new GraphicsPipeline[] {under, pipeline}) {
            commands.bindPipeline(frame.commandBuffer(), pass);
            commands.bindDescriptorSet(frame.commandBuffer(), pass, bindingSet(), frame.bindings());
            commands.push(frame.commandBuffer(), pass, Vk.SHADER_STAGE_VERTEX_BIT | Vk.SHADER_STAGE_FRAGMENT_BIT, push,
                    PUSH_BYTES);
            commands.draw(frame.commandBuffer(), 6 * grid.bubbles());
        }
    }

    @Override
    public void close() {
        if (pipeline != null) {
            pipeline.close();
            under.close();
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

    /**
     * The varying a bubble's vertices hand on: where in the disc ({@code x, y} in −1..1), the bubble's centre's depth,
     * and its radius, in the view's units.
     */
    private static final int DISC_LOCATION = 0;

    /**
     * The vertex stage: the bubble the vertex is of, and which corner, its centre and radius read from the feed, the
     * centre turned into the eye's frame, the corner put a radius out across the view, and projected through the
     * march's pinhole.
     */
    byte[] vertexSpirv() {
        return vertexSpirv(false);
    }

    /**
     * The vertex stage for the bubbles on and above the surface, or, {@code under}, those rising through the water: the
     * feed marks a rising bubble by a negative radius, and each pass folds the other's away. An underwater bubble is
     * drawn without the view's depth, which holds the water's surface in front of it; so it is hidden here, whole, if
     * the solid lies between it and the eye, the solid's pose read from the light's parameters in the same slot.
     */
    byte[] vertexSpirv(boolean under) {
        PushConstants camera = block();
        Buffer feed = new Buffer(GRID, 0, F32);
        int offset = Caustics.words(grid.nx(), grid.ny(), grid.nz(), grid.light());
        ClipCurve depth = new ClipCurve(near, far);
        Body b = new Body();
        LocalVar index = b.let("index", new Expr.BuiltinRead(Builtin.VERTEX_INDEX));
        LocalVar bubble = b.let("bubble", div(v(index), i(6)));
        LocalVar corner = b.let("corner", mod(v(index), i(6)));
        // Two triangles: (−1,−1) (1,−1) (1,1), then (−1,−1) (1,1) (−1,1).
        LocalVar cx = b.let("cx", f(-1));
        LocalVar cy = b.let("cy", f(-1));
        b.when(or(or(eq(v(corner), i(1)), eq(v(corner), i(2))), eq(v(corner), i(4))), t -> t.set(cx, f(1)));
        b.when(or(or(eq(v(corner), i(2)), eq(v(corner), i(4))), eq(v(corner), i(5))), t -> t.set(cy, f(1)));
        LocalVar base = b.let("base", add(i(offset + Bubbles.HEADER), mul(v(bubble), i(Bubbles.SHOWN))));
        LocalVar shown = b.let("shown", load(feed, add(v(base), i(3))));
        LocalVar radius = b.let("radius", mul(abs(v(shown)), f(cell)));
        // This pass's bubbles only: rising ones (a negative radius) under, the rest above.
        LocalVar theirs = b.let("theirs", under ? lt(v(shown), f(0)) : gt(v(shown), f(0)));
        if (under) {
            int params = Caustics.paramsOffset(grid.nx(), grid.ny(), grid.nz(), grid.light());
            int[] n = {grid.nx(), grid.ny(), grid.nz()};
            Expr[] centre = new Expr[3];
            Expr[] toEye = new Expr[3];
            for (int k = 0; k < 3; k++) {
                centre[k] = v(b.let("node" + k, load(feed, add(v(base), i(k)))));
                Expr eye = add(div(pushed(camera, k), f(cell)), f((n[k] - 1) / 2.0));
                toEye[k] = v(b.let("toEye" + k, sub(eye, centre[k])));
            }
            Caustics.Box box = Caustics.Box.load(b, feed, params + 4);
            Expr hidden = and(gt(load(feed, i(params + Caustics.PARAM_WORDS - 1)), f(0.5)),
                    box.hits(b, "eye", centre[0], centre[1], centre[2], toEye[0], toEye[1], toEye[2], f(1)));
            b.when(hidden, t -> t.set(theirs, lt(f(1), f(0))));
        }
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
        LocalVar px = b.let("px", add(v(ax), mul(v(cx), v(radius))));
        LocalVar py = b.let("py", add(v(vy), mul(v(cy), v(radius))));
        // The quad at the ball's front, so the hardware's clip at the eye refuses a bubble the eye is inside.
        LocalVar qz = b.let("qz", sub(v(vz), v(radius)));
        LocalVar clip = b.let("clip", new Expr.VectorConstruct(VEC4, List.of(
                div(mul(pushed(camera, 6), v(px)), pushed(camera, 5)),
                neg(mul(pushed(camera, 6), v(py))),
                depth.clipZ(v(qz)),
                v(qz))));
        // An empty slot, or a bubble at or behind the near plane, is folded to one point: no area.
        b.when(or(not(v(theirs)), not(gt(v(qz), f(near)))),
                t -> t.set(clip, new Expr.VectorConstruct(VEC4, List.of(f(-4), f(-4), f(0.5), f(1)))));
        b.write(Builtin.POSITION, v(clip));
        b.write(InterfaceVar.output("vDisc", DISC_LOCATION, VEC4), vec4(vec3(v(cx), v(cy), v(vz)), v(radius)));
        Function main = new Function("main", new Type.FunctionType(Type.VOID, List.of()), b.finish());
        return new CoreToSpirv().lower(new CoreModule().addEntryPoint(EntryPoint.of(main, ShaderStage.VERTEX)))
                .toByteArray();
    }

    /**
     * The fragment stage: the disc of the ball facing the eye, its normal from where in the disc; the film's
     * reflection of the sky rising from {@link #CLEAR} through the middle to {@link #RIM} at the edge, and the sun's
     * glint in it; and the depth of the ball's front there. Outside the disc, the far plane, which draws nothing.
     */
    byte[] fragmentSpirv() {
        return fragmentSpirv(false);
    }

    /**
     * The fragment stage, for the bubbles above the surface or {@code under} it. One under is seen through the water:
     * its light tinted as the water tints it ({@link #UNDER_TINT}), and nothing outside its disc, as there is no depth
     * test here to refuse it.
     */
    byte[] fragmentSpirv(boolean under) {
        PushConstants camera = block();
        ClipCurve depth = new ClipCurve(near, far);
        InterfaceVar disc = InterfaceVar.input("vDisc", DISC_LOCATION, VEC4);
        InterfaceVar colour = InterfaceVar.output("fragColor", 0, VEC4);
        Body b = new Body();
        LocalVar dx = b.let("dx", component(input(disc), 0));
        LocalVar dy = b.let("dy", component(input(disc), 1));
        LocalVar centre = b.let("centre", component(input(disc), 2));
        LocalVar radius = b.let("radius", component(input(disc), 3));
        LocalVar r2 = b.let("r2", add(mul(v(dx), v(dx)), mul(v(dy), v(dy))));
        LocalVar nz = b.let("nz", sqrt(max(sub(f(1), v(r2)), f(0))));
        // The normal toward the eye is (dx, dy, −nz) in the eye's frame, the eye looking along +z; the sun is pushed
        // already turned into it. The eye's ray reflected about the normal: (2nz·dx, 2nz·dy, 1 − 2nz²).
        Expr sx = pushed(camera, 7);
        Expr sy = pushed(camera, 8);
        Expr sz = pushed(camera, 9);
        LocalVar mirror = b.let("mirror", max(add(add(mul(mul(f(2), v(nz)), mul(v(dx), sx)),
                mul(mul(f(2), v(nz)), mul(v(dy), sy))), mul(sub(f(1), mul(f(2), mul(v(nz), v(nz)))), sz)), f(0)));
        LocalVar glint = b.let("glint", Expr.MathCall.pow(v(mirror), f(GLINT)));
        // The film reflects more the more it is looked along: from the middle's clear to the rim's.
        LocalVar along = b.let("along", Expr.MathCall.pow(sub(f(1), v(nz)), f(RIM_POWER)));
        LocalVar alpha = b.let("alpha", min(f(1), add(add(f(CLEAR), mul(f(RIM - CLEAR), v(along))), v(glint))));
        LocalVar light = b.let("light", min(f(1), add(f(0.9), v(glint))));
        // Outside the disc, nothing: the far depth refuses it above, and its alpha does under, where nothing is tested.
        b.when(gt(v(r2), f(1)), t -> t.set(alpha, f(0)));
        double[] tint = under ? UNDER_TINT : new double[] {1, 1, 1};
        b.write(colour, vec4(vec3(mul(v(light), f(tint[0])), mul(v(light), f(tint[1])), mul(v(light), f(tint[2]))),
                under ? mul(v(alpha), f(UNDER_ALPHA)) : v(alpha)));
        LocalVar z = b.let("z", f(1));
        b.when(not(gt(v(r2), f(1))), t -> t.set(z, depth.ofViewZ(sub(v(centre), mul(v(radius), v(nz))))));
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
        return "BubbleTechnique[" + grid.bubbles() + " bubbles]";
    }
}
