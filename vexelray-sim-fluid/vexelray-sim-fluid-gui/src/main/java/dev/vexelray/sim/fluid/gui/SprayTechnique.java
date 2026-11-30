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
import static dev.supirvast.vastir.build.Body.floor;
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
import static dev.supirvast.vastir.build.Body.toFloat;
import static dev.supirvast.vastir.build.Body.v;
import static dev.supirvast.vastir.build.Body.vec3;
import static dev.supirvast.vastir.build.Body.vec4;

/**
 * The water a step keeps as thrown clear ({@link Spray}), drawn as its drops: each parcel as up to {@link #DROPS} of
 * them, strewn through a ball of its spread, each a small ball of water facing the eye at its own radius, or at about a
 * pixel ({@link #LEAST_PIXELS}) where it is smaller, then fainter by the share of that pixel it covers. A parcel that
 * stands for more drops than are drawn makes each drawn one stand for its share, as much more opaque. A drop is lit as
 * a bead of water against the sky: pale through its middle, brighter toward its rim, where it reflects the sky
 * ({@link #BODY}, {@link #RIM}), and the sun's glint in it. Blended over the rest of the view, in the same view as
 * {@link SurfaceTechnique} and through the same lens, tested against the view's depth so the water and the box hide
 * what is behind them; drawn after the water.
 *
 * <p>A drop is two triangles, six vertices, made in the vertex stage from the vertex's index alone: its parcel's place,
 * spread and drops are read from the feed's entry, where the step left them, and its place within the spread from a hash
 * of the fluid's slot the parcel is and which drop it is, so a drop keeps its place in the parcel from one step to the
 * next. An empty entry, or a drop past the parcel's count, is folded to a point and draws nothing.
 *
 * <p>The window's: made, realised, recorded and closed on the thread that records frames, as any technique is.
 */
public final class SprayTechnique implements RenderTechnique {

    /** The binding the feed is read from: the same feed {@link SurfaceTechnique#GRID} reads. */
    public static final String GRID = "grid";

    /** The drops drawn a parcel at most. */
    static final int DROPS = 24;

    /** How small a drop is drawn, in pixels of radius: smaller ones are drawn this size and fainter. */
    static final double LEAST_PIXELS = 0.7;

    /** How much of what is behind it a drop's middle stops, and its rim, where it reflects the sky. */
    static final double BODY = 0.45;
    static final double RIM = 0.9;

    /** The drop's own light, a pale sky's, and how tight the sun's glint is. */
    static final double[] TINT = {0.86, 0.93, 1.0};
    private static final double GLINT = 40;

    /** The push block: the eye, its yaw and pitch, the aspect, the focal length, the sun in the eye's frame, the height. */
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
        // Blended over what is drawn, tested against its depth but not writing it, so drops blend in any order.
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
        double[] s = BubbleTechnique.toEye(sun, eye.yaw(), eye.pitch());
        float[] words = {(float) eye.x(), (float) eye.y(), (float) eye.z(), (float) eye.yaw(), (float) eye.pitch(),
                (float) aspect, (float) focalLength, (float) s[0], (float) s[1], (float) s[2],
                (float) Math.max(1, frame.height()), 0};
        MemorySegment.copy(words, 0, push, ValueLayout.JAVA_FLOAT, 0, PUSH_FLOATS);
        commands.bindPipeline(frame.commandBuffer(), pipeline);
        commands.bindDescriptorSet(frame.commandBuffer(), pipeline, bindingSet(), frame.bindings());
        commands.push(frame.commandBuffer(), pipeline, Vk.SHADER_STAGE_VERTEX_BIT | Vk.SHADER_STAGE_FRAGMENT_BIT, push,
                PUSH_BYTES);
        commands.draw(frame.commandBuffer(), 6 * DROPS * grid.spray());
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
                "sunZ", "height", "pad0"}) {
            members.add(new PushConstants.Member(name, F32));
        }
        return new PushConstants(members);
    }

    private static final Type.Vector VEC4 = new Type.Vector(F32, 4);

    /** The varyings: where in the disc ({@code x, y} in −1..1), the drop's centre's depth and its radius; its coverage. */
    private static final int DISC_LOCATION = 0;
    private static final int LOOK_LOCATION = 1;

    /**
     * The vertex stage: which drop of which parcel, and which corner; the parcel read from the feed, the drop put in its
     * spread by a hash of its slot and number, turned into the eye's frame, the corner put a radius out across the view,
     * no less than {@link #LEAST_PIXELS}, and projected through the march's pinhole.
     */
    byte[] vertexSpirv() {
        PushConstants camera = block();
        Buffer feed = new Buffer(GRID, 0, F32);
        int offset = grid.sprayOffset() + Spray.HEADER;
        BubbleTechnique.ClipCurve depth = new BubbleTechnique.ClipCurve(near, far);
        Body b = new Body();
        LocalVar index = b.let("index", new Expr.BuiltinRead(Builtin.VERTEX_INDEX));
        LocalVar drop = b.let("drop", div(v(index), i(6)));
        LocalVar corner = b.let("corner", mod(v(index), i(6)));
        LocalVar parcel = b.let("parcel", div(v(drop), i(DROPS)));
        LocalVar which = b.let("which", toFloat(mod(v(drop), i(DROPS))));
        // Two triangles: (−1,−1) (1,−1) (1,1), then (−1,−1) (1,1) (−1,1).
        LocalVar cx = b.let("cx", f(-1));
        LocalVar cy = b.let("cy", f(-1));
        b.when(or(or(eq(v(corner), i(1)), eq(v(corner), i(2))), eq(v(corner), i(4))), t -> t.set(cx, f(1)));
        b.when(or(or(eq(v(corner), i(2)), eq(v(corner), i(4))), eq(v(corner), i(5))), t -> t.set(cy, f(1)));
        LocalVar base = b.let("base", add(i(offset), mul(v(parcel), i(Spray.SHOWN))));
        LocalVar radius = b.let("radius", load(feed, add(v(base), i(Spray.DROP))));
        LocalVar spread = b.let("spread", load(feed, add(v(base), i(Spray.SPREAD))));
        LocalVar count = b.let("count", max(load(feed, add(v(base), i(Spray.DROPS))), f(1)));
        LocalVar slot = b.let("slot", load(feed, add(v(base), i(Spray.SLOT))));
        LocalVar drawn = b.let("drawn", min(v(count), f(DROPS)));
        LocalVar live = b.let("live", and(gt(v(radius), f(0)), lt(v(which), v(drawn))));
        // Where in the spread: a direction and a distance from a hash of the slot and the drop, the distance's cube root
        // so the drops fill the ball evenly.
        LocalVar seed = b.let("seed", add(mul(sub(v(slot), mul(floor(div(v(slot), f(4096))), f(4096))), f(0.1031)),
                mul(v(which), f(7.31))));
        LocalVar[] h = new LocalVar[4];
        for (int k = 0; k < 4; k++) {
            h[k] = b.let("h" + k, hash(b, "hh" + k, add(v(seed), f(17.17 * (k + 1)))));
        }
        Expr[] dir = {sub(mul(f(2), v(h[0])), f(1)), sub(mul(f(2), v(h[1])), f(1)), sub(mul(f(2), v(h[2])), f(1))};
        LocalVar size = b.let("size", max(sqrt(add(add(mul(dir[0], dir[0]), mul(dir[1], dir[1])), mul(dir[2], dir[2]))),
                f(1e-3)));
        LocalVar reach = b.let("reach", div(mul(v(spread), Expr.MathCall.pow(v(h[3]), f(1.0 / 3))), v(size)));
        int[] nodes = {grid.nx(), grid.ny(), grid.nz()};
        Expr[] world = new Expr[3];
        for (int k = 0; k < 3; k++) {
            world[k] = mul(sub(add(load(feed, add(v(base), i(k))), mul(dir[k], v(reach))), f((nodes[k] - 1) / 2.0)),
                    f(cell));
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
        // A pixel's size at the drop's depth: the view's height spans two units of the pinhole's y at the focal length.
        LocalVar pixel = b.let("pixel", div(mul(f(2), max(v(vz), f(near))), mul(pushed(camera, 6), pushed(camera, 10))));
        LocalVar shown = b.let("shown", max(v(radius), mul(f(LEAST_PIXELS), v(pixel))));
        // What it covers of what it is drawn over, for the drops it stands for.
        LocalVar share = b.let("share", div(v(radius), v(shown)));
        LocalVar cover = b.let("cover", min(f(1), div(mul(mul(v(share), v(share)), v(count)), v(drawn))));
        LocalVar px = b.let("px", add(v(ax), mul(v(cx), v(shown))));
        LocalVar py = b.let("py", add(v(vy), mul(v(cy), v(shown))));
        LocalVar qz = b.let("qz", sub(v(vz), v(shown)));
        LocalVar clip = b.let("clip", new Expr.VectorConstruct(VEC4, List.of(
                div(mul(pushed(camera, 6), v(px)), pushed(camera, 5)),
                neg(mul(pushed(camera, 6), v(py))),
                depth.clipZ(v(qz)),
                v(qz))));
        b.when(or(not(v(live)), not(gt(v(qz), f(near)))),
                t -> t.set(clip, new Expr.VectorConstruct(VEC4, List.of(f(-4), f(-4), f(0.5), f(1)))));
        b.write(Builtin.POSITION, v(clip));
        b.write(InterfaceVar.output("vDisc", DISC_LOCATION, VEC4), vec4(vec3(v(cx), v(cy), v(vz)), v(shown)));
        b.write(InterfaceVar.output("vLook", LOOK_LOCATION, VEC4), vec4(vec3(v(cover), f(0), f(0)), f(0)));
        Function main = new Function("main", new Type.FunctionType(Type.VOID, List.of()), b.finish());
        return new CoreToSpirv().lower(new CoreModule().addEntryPoint(EntryPoint.of(main, ShaderStage.VERTEX)))
                .toByteArray();
    }

    /** A number in {@code [0, 1)} from {@code x}: the fraction of a large multiple of its sine. */
    private static Expr hash(Body b, String name, Expr x) {
        LocalVar s = b.let(name, mul(Expr.MathCall.sin(x), f(43758.5453)));
        return sub(v(s), floor(v(s)));
    }

    /**
     * The fragment stage: the disc of the bead facing the eye, its normal from where in the disc; what it stops rising
     * from {@link #BODY} through the middle to {@link #RIM} at the edge, the sun's glint added, all by its coverage; and
     * the depth of its front there. Outside the disc, the far plane, which the depth test refuses.
     */
    byte[] fragmentSpirv() {
        PushConstants camera = block();
        BubbleTechnique.ClipCurve depth = new BubbleTechnique.ClipCurve(near, far);
        InterfaceVar disc = InterfaceVar.input("vDisc", DISC_LOCATION, VEC4);
        InterfaceVar look = InterfaceVar.input("vLook", LOOK_LOCATION, VEC4);
        InterfaceVar colour = InterfaceVar.output("fragColor", 0, VEC4);
        Body b = new Body();
        LocalVar dx = b.let("dx", component(input(disc), 0));
        LocalVar dy = b.let("dy", component(input(disc), 1));
        LocalVar centre = b.let("centre", component(input(disc), 2));
        LocalVar radius = b.let("radius", component(input(disc), 3));
        LocalVar cover = b.let("cover", component(input(look), 0));
        LocalVar r2 = b.let("r2", add(mul(v(dx), v(dx)), mul(v(dy), v(dy))));
        LocalVar nz = b.let("nz", sqrt(max(sub(f(1), v(r2)), f(0))));
        Expr sx = pushed(camera, 7);
        Expr sy = pushed(camera, 8);
        Expr sz = pushed(camera, 9);
        LocalVar mirror = b.let("mirror", max(add(add(mul(mul(f(2), v(nz)), mul(v(dx), sx)),
                mul(mul(f(2), v(nz)), mul(v(dy), sy))), mul(sub(f(1), mul(f(2), mul(v(nz), v(nz)))), sz)), f(0)));
        LocalVar glint = b.let("glint", Expr.MathCall.pow(v(mirror), f(GLINT)));
        LocalVar along = b.let("along", mul(sub(f(1), v(nz)), sub(f(1), v(nz))));
        LocalVar alpha = b.let("alpha", mul(v(cover),
                min(f(1), add(add(f(BODY), mul(f(RIM - BODY), v(along))), v(glint)))));
        LocalVar light = b.let("light", min(f(1), add(f(0.92), v(glint))));
        b.when(gt(v(r2), f(1)), t -> t.set(alpha, f(0)));
        b.write(colour, vec4(vec3(mul(v(light), f(TINT[0])), mul(v(light), f(TINT[1])), mul(v(light), f(TINT[2]))),
                v(alpha)));
        LocalVar z = b.let("z", f(1));
        b.when(not(gt(v(r2), f(1))), t -> t.set(z, depth.ofViewZ(sub(v(centre), mul(v(radius), v(nz))))));
        b.write(Builtin.FRAG_DEPTH, v(z));
        Function main = new Function("main", new Type.FunctionType(Type.VOID, List.of()), b.finish());
        return new CoreToSpirv().lower(new CoreModule().addEntryPoint(EntryPoint.of(main, ShaderStage.FRAGMENT)))
                .toByteArray();
    }

    @Override
    public String toString() {
        return "SprayTechnique[" + grid.spray() + " parcels]";
    }
}
