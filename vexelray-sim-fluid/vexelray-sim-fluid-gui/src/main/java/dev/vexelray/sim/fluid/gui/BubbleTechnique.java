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
import static dev.supirvast.vastir.build.Body.clamp;
import static dev.supirvast.vastir.build.Body.component;
import static dev.supirvast.vastir.build.Body.div;
import static dev.supirvast.vastir.build.Body.eq;
import static dev.supirvast.vastir.build.Body.f;
import static dev.supirvast.vastir.build.Body.floor;
import static dev.supirvast.vastir.build.Body.gt;
import static dev.supirvast.vastir.build.Body.i;
import static dev.supirvast.vastir.build.Body.input;
import static dev.supirvast.vastir.build.Body.load;
import static dev.supirvast.vastir.build.Body.lt;
import static dev.supirvast.vastir.build.Body.max;
import static dev.supirvast.vastir.build.Body.min;
import static dev.supirvast.vastir.build.Body.mix;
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
    /** The spray's drops ({@link Drops}), tested against the depth as the floating bubbles are. */
    private GraphicsPipeline drops;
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
        drops = new GraphicsPipeline(device, ctx.renderPass(), ctx.width(), ctx.height(),
                dropVertexSpirv(), "main", dropFragmentSpirv(), "main",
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
        for (GraphicsPipeline pass : new GraphicsPipeline[] {under, drops, pipeline}) {
            commands.bindPipeline(frame.commandBuffer(), pass);
            commands.bindDescriptorSet(frame.commandBuffer(), pass, bindingSet(), frame.bindings());
            commands.push(frame.commandBuffer(), pass, Vk.SHADER_STAGE_VERTEX_BIT | Vk.SHADER_STAGE_FRAGMENT_BIT, push,
                    PUSH_BYTES);
            commands.draw(frame.commandBuffer(), 6 * (pass == drops ? Drops.CAP : grid.bubbles()));
        }
    }

    @Override
    public void close() {
        if (pipeline != null) {
            pipeline.close();
            under.close();
            drops.close();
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
     * drawn where the water's face shows it, bent by it ({@link #bent}), and without the view's depth, which holds that
     * face in front of it; so it is hidden here, whole, if the solid lies on its sight line, in the water or out of it,
     * the solid's pose read from the light's parameters in the same slot.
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
        Expr[] world = new Expr[3];
        int[] nodes = {grid.nx(), grid.ny(), grid.nz()};
        if (under) {
            Expr[] seen = bent(b, camera, feed, v(base), offset);
            int params = Caustics.paramsOffset(grid.nx(), grid.ny(), grid.nz(), grid.light());
            Caustics.Box box = Caustics.Box.load(b, feed, params + 4);
            Expr[] p = {seen[3], seen[4], seen[5]};
            Expr[] s = {seen[6], seen[7], seen[8]};
            Expr[] e = {seen[9], seen[10], seen[11]};
            // Hidden if the solid is on either leg of the sight line: from the bubble up to the surface, and on to the eye.
            Expr inWater = box.hits(b, "wet", p[0], p[1], p[2], sub(s[0], p[0]), sub(s[1], p[1]), sub(s[2], p[2]), f(1));
            Expr inAir = box.hits(b, "dry", s[0], s[1], s[2], sub(e[0], s[0]), sub(e[1], s[1]), sub(e[2], s[2]), f(1));
            Expr hidden = and(gt(load(feed, i(params + Caustics.PARAM_WORDS - 1)), f(0.5)), or(inWater, inAir));
            b.when(hidden, t -> t.set(theirs, lt(f(1), f(0))));
            for (int k = 0; k < 3; k++) {
                world[k] = mul(sub(seen[k], f((nodes[k] - 1) / 2.0)), f(cell));
            }
        } else {
            for (int k = 0; k < 3; k++) {
                world[k] = mul(sub(load(feed, add(v(base), i(k))), f((nodes[k] - 1) / 2.0)), f(cell));
            }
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
     * How long a drop is streaked over, in seconds: an eye's or a camera's exposure, a little under a frame, so a drop
     * flying a few metres a second shows as the short streak it would, not a dot hopping centimetres a frame.
     */
    static final double SHUTTER = 1.0 / 120;

    /**
     * How far a ball of water bends what is seen through it, as a share of where in its disc: a drop is a strong lens
     * that turns the view behind it upside down, the sky at its foot and the pool or ground at its crown.
     */
    private static final double LENS = 1.2;

    /** What a drop shows looking down through it: the pool's water, in linear light. */
    private static final double[] BELOW = {0.12, 0.30, 0.38};

    /** How much of what is behind a drop it hides: most, as a lens shows its own picture; less when streaked. */
    private static final double DROP_ALPHA = 0.9;

    /** The varying the drop's vertices add: its streak's half length in radii, and the streak's direction. */
    private static final int STREAK_LOCATION = 1;

    /**
     * The vertex stage of the spray's drops ({@link Drops}): each a ball at its own radius, its quad stretched along its
     * motion across the view by {@link #SHUTTER} of it. A slot of radius zero is folded away.
     */
    byte[] dropVertexSpirv() {
        PushConstants camera = block();
        Buffer feed = new Buffer(GRID, 0, F32);
        int offset = Caustics.words(grid.nx(), grid.ny(), grid.nz(), grid.light())
                + Bubbles.words(grid.bubbles(), grid.nx() * grid.nz());
        ClipCurve depth = new ClipCurve(near, far);
        Body b = new Body();
        LocalVar index = b.let("index", new Expr.BuiltinRead(Builtin.VERTEX_INDEX));
        LocalVar drop = b.let("drop", div(v(index), i(6)));
        LocalVar corner = b.let("corner", mod(v(index), i(6)));
        LocalVar cx = b.let("cx", f(-1));
        LocalVar cy = b.let("cy", f(-1));
        b.when(or(or(eq(v(corner), i(1)), eq(v(corner), i(2))), eq(v(corner), i(4))), t -> t.set(cx, f(1)));
        b.when(or(or(eq(v(corner), i(2)), eq(v(corner), i(4))), eq(v(corner), i(5))), t -> t.set(cy, f(1)));
        LocalVar base = b.let("base", add(i(offset + Drops.HEADER), mul(v(drop), i(Drops.SHOWN))));
        LocalVar radius = b.let("radius", mul(load(feed, add(v(base), i(Drops.RADIUS))), f(cell)));
        int[] nodes = {grid.nx(), grid.ny(), grid.nz()};
        Expr[] world = new Expr[3];
        Expr[] motion = new Expr[3];
        for (int k = 0; k < 3; k++) {
            world[k] = sub(mul(sub(load(feed, add(v(base), i(k))), f((nodes[k] - 1) / 2.0)), f(cell)), pushed(camera, k));
            motion[k] = mul(load(feed, add(v(base), i(4 + k))), f(cell * SHUTTER));
        }
        Expr[] at = toView(b, "at", camera, world);
        Expr[] moved = toView(b, "moved", camera, motion);
        // The streak across the view: its length, and its direction, or across if it hardly moves.
        LocalVar streak = b.let("streak", sqrt(add(mul(moved[0], moved[0]), mul(moved[1], moved[1]))));
        LocalVar ux = b.let("ux", f(1));
        LocalVar uy = b.let("uy", f(0));
        b.when(gt(v(streak), f(1e-7)), t -> {
            t.set(ux, div(moved[0], v(streak)));
            t.set(uy, div(moved[1], v(streak)));
        });
        LocalVar half = b.let("half", mul(f(0.5), v(streak)));
        LocalVar reach = b.let("reach", add(v(radius), v(half)));
        // Along the streak by the corner's x, across it by its y.
        LocalVar px = b.let("px", add(at[0], sub(mul(mul(v(cx), v(reach)), v(ux)), mul(mul(v(cy), v(radius)), v(uy)))));
        LocalVar py = b.let("py", add(at[1], add(mul(mul(v(cx), v(reach)), v(uy)), mul(mul(v(cy), v(radius)), v(ux)))));
        LocalVar qz = b.let("qz", sub(at[2], v(radius)));
        LocalVar clip = b.let("clip", new Expr.VectorConstruct(VEC4, List.of(
                div(mul(pushed(camera, 6), v(px)), pushed(camera, 5)),
                neg(mul(pushed(camera, 6), v(py))),
                depth.clipZ(v(qz)),
                v(qz))));
        b.when(or(not(gt(v(radius), f(0))), not(gt(v(qz), f(near)))),
                t -> t.set(clip, new Expr.VectorConstruct(VEC4, List.of(f(-4), f(-4), f(0.5), f(1)))));
        b.write(Builtin.POSITION, v(clip));
        LocalVar radii = b.let("radii", div(v(half), max(v(radius), f(1e-9))));
        b.write(InterfaceVar.output("vDisc", DISC_LOCATION, VEC4),
                vec4(vec3(mul(v(cx), add(f(1), v(radii))), v(cy), at[2]), v(radius)));
        b.write(InterfaceVar.output("vStreak", STREAK_LOCATION, VEC4), vec4(vec3(v(radii), v(ux), v(uy)), f(0)));
        Function main = new Function("main", new Type.FunctionType(Type.VOID, List.of()), b.finish());
        return new CoreToSpirv().lower(new CoreModule().addEntryPoint(EntryPoint.of(main, ShaderStage.VERTEX)))
                .toByteArray();
    }

    /**
     * The fragment stage of a drop: the capsule its streak sweeps, its normal the ball's at the nearest point of the
     * streak's spine. What it shows is the sky through it upside down ({@link #LENS}), the pool where that looks down,
     * the sky in its rim by Fresnel, and the sun's glint; fainter the longer its streak, as its light is spread along it.
     */
    byte[] dropFragmentSpirv() {
        PushConstants camera = block();
        ClipCurve depth = new ClipCurve(near, far);
        InterfaceVar disc = InterfaceVar.input("vDisc", DISC_LOCATION, VEC4);
        InterfaceVar streak = InterfaceVar.input("vStreak", STREAK_LOCATION, VEC4);
        InterfaceVar colour = InterfaceVar.output("fragColor", 0, VEC4);
        Body b = new Body();
        LocalVar along = b.let("along", component(input(disc), 0));
        LocalVar across = b.let("across", component(input(disc), 1));
        LocalVar centre = b.let("centre", component(input(disc), 2));
        LocalVar radius = b.let("radius", component(input(disc), 3));
        LocalVar radii = b.let("radii", component(input(streak), 0));
        LocalVar ux = b.let("ux", component(input(streak), 1));
        LocalVar uy = b.let("uy", component(input(streak), 2));
        // Off the spine, in radii: the ball there.
        LocalVar q = b.let("q", mul(Expr.MathCall.sign(v(along)), max(sub(abs(v(along)), v(radii)), f(0))));
        LocalVar r2 = b.let("r2", add(mul(v(q), v(q)), mul(v(across), v(across))));
        LocalVar nz = b.let("nz", sqrt(max(sub(f(1), v(r2)), f(0))));
        LocalVar dx = b.let("dx", sub(mul(v(q), v(ux)), mul(v(across), v(uy))));
        LocalVar dy = b.let("dy", add(mul(v(q), v(uy)), mul(v(across), v(ux))));
        // The world's up, in the eye's frame.
        LocalVar upY = b.let("upY", Expr.MathCall.cos(pushed(camera, 4)));
        LocalVar upZ = b.let("upZ", neg(Expr.MathCall.sin(pushed(camera, 4))));
        // Reflected: (2nz·dx, 2nz·dy, 1 − 2nz²), as a bubble's; through it, bent across and turned over.
        Expr[] mirror = {mul(mul(f(2), v(nz)), v(dx)), mul(mul(f(2), v(nz)), v(dy)),
                sub(f(1), mul(f(2), mul(v(nz), v(nz))))};
        Expr[] through = unit(b, "through", mul(f(-LENS), v(dx)), mul(f(-LENS), v(dy)), f(1));
        Expr[] sky = backdrop(b, "sky", add(mul(mirror[1], v(upY)), mul(mirror[2], v(upZ))), WaterShading.HORIZON);
        Expr[] seen = backdrop(b, "seen", add(mul(through[1], v(upY)), mul(through[2], v(upZ))), BELOW);
        LocalVar fresnel = b.let("fresnel", add(f(0.02), mul(f(0.98),
                Expr.MathCall.pow(sub(f(1), v(nz)), f(5)))));
        LocalVar sun = b.let("sun", max(add(add(mul(mirror[0], pushed(camera, 7)), mul(mirror[1], pushed(camera, 8))),
                mul(mirror[2], pushed(camera, 9))), f(0)));
        LocalVar glint = b.let("glint", mul(f(3), Expr.MathCall.pow(v(sun), f(120))));
        Expr[] rgb = new Expr[3];
        for (int k = 0; k < 3; k++) {
            Expr linear = add(add(mul(sub(f(1), v(fresnel)), seen[k]), mul(v(fresnel), sky[k])), v(glint));
            rgb[k] = Expr.MathCall.pow(min(max(linear, f(0)), f(1)), f(1 / 2.2));
        }
        LocalVar alpha = b.let("alpha", div(f(DROP_ALPHA), add(f(1), v(radii))));
        b.when(gt(v(r2), f(1)), t -> t.set(alpha, f(0)));
        b.write(colour, vec4(vec3(rgb[0], rgb[1], rgb[2]), v(alpha)));
        LocalVar z = b.let("z", f(1));
        b.when(not(gt(v(r2), f(1))), t -> t.set(z, depth.ofViewZ(sub(v(centre), mul(v(radius), v(nz))))));
        b.write(Builtin.FRAG_DEPTH, v(z));
        Function main = new Function("main", new Type.FunctionType(Type.VOID, List.of()), b.finish());
        return new CoreToSpirv().lower(new CoreModule().addEntryPoint(EntryPoint.of(main, ShaderStage.FRAGMENT)))
                .toByteArray();
    }

    /**
     * What lies along a direction whose height is {@code up} (its share along the world's up): the sky from horizon to
     * zenith above, as the water reflects it ({@link WaterShading}), and {@code below} under the horizon. Linear light.
     */
    private static Expr[] backdrop(Body b, String name, Expr up, double[] below) {
        LocalVar height = b.let(name + "up", up);
        LocalVar high = b.let(name + "high", min(max(div(v(height), f(0.7)), f(0)), f(1)));
        LocalVar over = b.let(name + "over", min(max(div(add(v(height), f(0.08)), f(0.1)), f(0)), f(1)));
        Expr[] out = new Expr[3];
        for (int k = 0; k < 3; k++) {
            Expr sky = mix(f(WaterShading.HORIZON[k]), f(WaterShading.ZENITH[k]), v(high));
            out[k] = v(b.let(name + k, mix(f(below[k]), sky, v(over))));
        }
        return out;
    }

    /** A world offset from the eye in the eye's frame: {@code x} right, {@code y} up, {@code z} forward. */
    private static Expr[] toView(Body b, String name, PushConstants camera, Expr[] r) {
        LocalVar cyaw = b.let(name + "cyaw", Expr.MathCall.cos(pushed(camera, 3)));
        LocalVar syaw = b.let(name + "syaw", Expr.MathCall.sin(pushed(camera, 3)));
        LocalVar cpitch = b.let(name + "cpitch", Expr.MathCall.cos(pushed(camera, 4)));
        LocalVar spitch = b.let(name + "spitch", Expr.MathCall.sin(pushed(camera, 4)));
        LocalVar ax = b.let(name + "x", sub(mul(r[0], v(cyaw)), mul(r[2], v(syaw))));
        LocalVar az = b.let(name + "az", add(mul(r[0], v(syaw)), mul(r[2], v(cyaw))));
        LocalVar vy = b.let(name + "y", add(mul(r[1], v(cpitch)), mul(v(az), v(spitch))));
        LocalVar vz = b.let(name + "z", sub(mul(v(az), v(cpitch)), mul(r[1], v(spitch))));
        return new Expr[] {v(ax), v(vy), v(vz)};
    }

    /** Water's index, for the sight line into it: the march's ({@link WaterShading}). */
    private static final double WATER = 1.33;

    /** Rounds of finding where a bubble's sight line crosses the water's face, and the share of the miss each corrects. */
    private static final int AIMS = 6;
    private static final double AIM = 0.6;

    /**
     * Where a bubble under the water is seen, as the march sees the solid under it: through the face of the water the
     * eye looks in by, bent there by Snell's law. The face is the one the straight line from the eye to the bubble
     * enters the water's box by: the surface, its height a column from the feed, waves and all, or the flat floor or a
     * side, met from below or beside the pool. The point {@code S} on it whose bent ray passes the bubble is found in
     * {@link #AIMS} rounds, each moving {@code S} along the face against where the ray missed. The bubble is then put
     * along the eye's ray to {@code S}, as far as the path in air and the path in water shortened by the index, as a
     * flat face shows a thing under it nearer than it is. An eye in the water sees it where it is.
     *
     * @return in nodes: where it is seen (0–2), where it is (3–5), {@code S} (6–8), and the eye (9–11)
     */
    private Expr[] bent(Body b, PushConstants camera, Buffer feed, Expr base, int offset) {
        int[] n = {grid.nx(), grid.ny(), grid.nz()};
        int heights = offset + Bubbles.heights(grid.bubbles());
        double lo = Caustics.LINING;
        Expr[] p = new Expr[3];
        Expr[] e = new Expr[3];
        for (int k = 0; k < 3; k++) {
            p[k] = v(b.let("node" + k, load(feed, add(base, i(k)))));
            e[k] = v(b.let("eyeNode" + k, add(div(pushed(camera, k), f(cell)), f((n[k] - 1) / 2.0))));
        }
        Expr[] level = surface(b, "level", feed, heights, p[0], p[2]);
        Expr[] low = {f(lo), f(lo), f(lo)};
        Expr[] high = {f(n[0] - 1 - lo), level[0], f(n[2] - 1 - lo)};
        // Where the straight line enters the water's box along each axis, and which axis enters last: that face.
        LocalVar[] enter = new LocalVar[3];
        for (int k = 0; k < 3; k++) {
            LocalVar t = b.let("enter" + k, f(-1));
            Expr span = add(sub(p[k], e[k]), f(1e-6));
            final int axis = k;
            b.when(lt(e[k], low[k]), u -> u.set(t, div(sub(low[axis], e[axis]), span)));
            b.when(gt(e[k], high[k]), u -> u.set(t, div(sub(high[axis], e[axis]), span)));
            enter[k] = t;
        }
        LocalVar at = b.let("enterAt", max(v(enter[0]), max(v(enter[1]), v(enter[2]))));
        LocalVar wet = b.let("eyeWet", not(gt(v(at), f(0))));
        LocalVar top = b.let("onTop", and(eq(v(at), v(enter[1])), gt(e[1], high[1])));
        // The flat face's outward normal: toward the eye along the axis entered by.
        LocalVar[] normal = new LocalVar[3];
        for (int k = 0; k < 3; k++) {
            LocalVar side = b.let("face" + k, f(0));
            final int axis = k;
            b.when(eq(v(at), v(enter[k])), u -> u.set(side, Expr.MathCall.sign(sub(e[axis], p[axis]))));
            normal[k] = side;
        }
        LocalVar along = b.let("along", clamp(v(at), f(0), f(1)));
        LocalVar[] s = new LocalVar[3];
        for (int k = 0; k < 3; k++) {
            s[k] = b.let("cross" + k, add(e[k], mul(sub(p[k], e[k]), v(along))));
        }
        double eta = 1 / WATER;
        for (int round = 0; round <= AIMS; round++) {
            String r = "aim" + round;
            // On the surface, the face is where the waves have it, and leans as they do.
            Expr[] there = surface(b, r + "h", feed, heights, v(s[0]), v(s[2]));
            LocalVar size = b.let(r + "nl", length(there[1], f(1), there[2]));
            b.when(v(top), u -> {
                u.set(s[1], there[0]);
                u.set(normal[0], div(neg(there[1]), v(size)));
                u.set(normal[1], div(f(1), v(size)));
                u.set(normal[2], div(neg(there[2]), v(size)));
            });
            if (round == AIMS) {
                break;
            }
            Expr[] d = unit(b, r + "d", sub(v(s[0]), e[0]), sub(v(s[1]), e[1]), sub(v(s[2]), e[2]));
            LocalVar cosi = b.let(r + "cos", neg(dot(normal, d)));
            LocalVar root = b.let(r + "root", sqrt(max(sub(f(1), mul(f(eta * eta), sub(f(1), mul(v(cosi), v(cosi))))),
                    f(0))));
            LocalVar bend = b.let(r + "bend", sub(mul(f(eta), v(cosi)), v(root)));
            Expr[] ray = new Expr[3];
            for (int k = 0; k < 3; k++) {
                ray[k] = v(b.let(r + "ray" + k, add(mul(f(eta), d[k]), mul(v(bend), v(normal[k])))));
            }
            // Where the bent ray passes nearest the bubble, how far it misses, and that miss along the face.
            LocalVar reach = b.let(r + "reach", add(add(mul(sub(p[0], v(s[0])), ray[0]),
                    mul(sub(p[1], v(s[1])), ray[1])), mul(sub(p[2], v(s[2])), ray[2])));
            Expr[] miss = new Expr[3];
            for (int k = 0; k < 3; k++) {
                miss[k] = v(b.let(r + "miss" + k, sub(add(v(s[k]), mul(ray[k], v(reach))), p[k])));
            }
            LocalVar off = b.let(r + "off", dot(normal, miss));
            for (int k = 0; k < 3; k++) {
                b.set(s[k], sub(v(s[k]), mul(f(AIM), sub(miss[k], mul(v(normal[k]), v(off))))));
            }
        }
        Expr[] d = unit(b, "seenD", sub(v(s[0]), e[0]), sub(v(s[1]), e[1]), sub(v(s[2]), e[2]));
        LocalVar inAir = b.let("inAir", length(sub(v(s[0]), e[0]), sub(v(s[1]), e[1]), sub(v(s[2]), e[2])));
        LocalVar inWater = b.let("inWater", length(sub(p[0], v(s[0])), sub(p[1], v(s[1])), sub(p[2], v(s[2]))));
        LocalVar far = b.let("seenAt", add(v(inAir), div(v(inWater), f(WATER))));
        Expr[] out = new Expr[12];
        LocalVar[] seen = new LocalVar[3];
        for (int k = 0; k < 3; k++) {
            seen[k] = b.let("seen" + k, add(e[k], mul(d[k], v(far))));
        }
        // An eye in the water: no face between, seen where it is, and the line to it straight.
        b.when(v(wet), u -> {
            for (int k = 0; k < 3; k++) {
                u.set(seen[k], p[k]);
                u.set(s[k], e[k]);
            }
        });
        for (int k = 0; k < 3; k++) {
            out[k] = v(seen[k]);
            out[3 + k] = p[k];
            out[6 + k] = v(s[k]);
            out[9 + k] = e[k];
        }
        return out;
    }

    /**
     * The surface's height at {@code (x, z)}, bilinear over the columns the feed holds from {@code from}, in nodes, and
     * its slope along {@code x} and {@code z}: the same four columns' differences.
     */
    private Expr[] surface(Body b, String name, Buffer feed, int from, Expr x, Expr z) {
        int nx = grid.nx();
        int nz = grid.nz();
        LocalVar cx = b.let(name + "cx", clamp(x, f(0), f(nx - 1.001)));
        LocalVar cz = b.let(name + "cz", clamp(z, f(0), f(nz - 1.001)));
        LocalVar x0 = b.let(name + "x0", floor(v(cx)));
        LocalVar z0 = b.let(name + "z0", floor(v(cz)));
        LocalVar tx = b.let(name + "tx", sub(v(cx), v(x0)));
        LocalVar tz = b.let(name + "tz", sub(v(cz), v(z0)));
        Expr[][] h = new Expr[2][2];
        for (int a = 0; a < 2; a++) {
            for (int c = 0; c < 2; c++) {
                h[a][c] = v(b.let(name + a + c, load(feed, add(i(from),
                        toInt(add(mul(add(v(z0), f(c)), f(nx)), add(v(x0), f(a))))))));
            }
        }
        return new Expr[] {
                v(b.let(name, mix(mix(h[0][0], h[1][0], v(tx)), mix(h[0][1], h[1][1], v(tx)), v(tz)))),
                v(b.let(name + "gx", mix(sub(h[1][0], h[0][0]), sub(h[1][1], h[0][1]), v(tz)))),
                v(b.let(name + "gz", mix(sub(h[0][1], h[0][0]), sub(h[1][1], h[1][0]), v(tx))))};
    }

    private static Expr dot(LocalVar[] a, Expr[] c) {
        return add(add(mul(v(a[0]), c[0]), mul(v(a[1]), c[1])), mul(v(a[2]), c[2]));
    }

    private static Expr length(Expr x, Expr y, Expr z) {
        return sqrt(add(add(mul(x, x), mul(y, y)), mul(z, z)));
    }

    private static Expr[] unit(Body b, String name, Expr x, Expr y, Expr z) {
        LocalVar[] c = {b.let(name + "x", x), b.let(name + "y", y), b.let(name + "z", z)};
        LocalVar size = b.let(name + "len", max(length(v(c[0]), v(c[1]), v(c[2])), f(1e-9)));
        return new Expr[] {div(v(c[0]), v(size)), div(v(c[1]), v(size)), div(v(c[2]), v(size))};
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
