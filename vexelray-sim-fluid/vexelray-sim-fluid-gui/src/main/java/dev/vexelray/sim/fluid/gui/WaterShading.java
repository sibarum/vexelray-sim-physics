package dev.vexelray.sim.fluid.gui;

import dev.supirvast.vastir.core.Expr;
import dev.supirvast.vastir.core.Function;
import dev.supirvast.vastir.core.MathFn;
import dev.vexelray.ir.Ir;
import dev.vexelray.shader.Bindings;
import dev.vexelray.shader.Shading;
import dev.vexelray.shader.ShadingPoint;

import java.util.List;

/**
 * The simulation's water lit as water in a pool: what the eye sees at a point of the surface is the sky reflected in
 * it, weighted by Fresnel, and what lies behind it, through the water between.
 *
 * <h2>The parts</h2>
 *
 * <ul>
 *   <li><b>Reflection.</b> A sky of two tones and a ground below the horizon, read along the reflected ray, in the
 *       proportion Schlick's Fresnel gives a surface of index 1.33: about one part in fifty looking straight down,
 *       nearly all of it at a grazing angle. That is what makes the far side of a pool a mirror and the near side
 *       a window.</li>
 *   <li><b>The sun.</b> Two highlights from the key light, a tight one and a broad one.</li>
 *   <li><b>The pool.</b> The grid's box, inside the fluid's walls, is lined with tiles: the refracted ray ends where
 *       it leaves that box, so the water's far faces are never seen through, only the pool's floor and walls. The floor
 *       is lit by the light the surface gathers onto it ({@link Caustics}), red, green and blue apart, when the grid's
 *       feed carries it, and the walls by theirs; without them, by the sun as a flat surface would let it through.</li>
 *   <li><b>The body.</b> The refracted ray is walked to the tiles, reading {@code mass} as it goes, and Beer–Lambert
 *       absorption over that depth decides how much of the light from behind gets through and how much of the water's
 *       own scattered colour replaces it. Red is absorbed first, so a thin sheet is clear and a deep pool blue.</li>
 * </ul>
 *
 * <p>All of this is in linear light. The target the view draws into is UNORM and stores what it is given, so the
 * model ends by tone-mapping and encoding to display gamma itself. The scene's albedo is taken as a display-space
 * colour, as it was when it was the whole picture, and is decoded to linear to be the water's scattered colour.
 *
 * <p>The walk into the water is a fixed number of samples, unrolled: a shading model emits one expression, with
 * bindings, and no loop. Each sample is one call to {@code mass} — eight loads — at the hit point only, which beside
 * a march of hundreds of field calls a pixel costs nothing measurable.
 *
 * <h2>With surroundings</h2>
 *
 * <p>Given what another technique draws around the water ({@link SurfaceTechnique.Surroundings}), the two rays ask it
 * as well: the mirror shows what the reflected ray meets there, a body above the water or that picture's sky, and the
 * body shows a body under the water where the refracted ray meets one before the tiles. The sun is that picture's
 * light, so the glints, and the light on the floor, are where its shading says the light comes from. That picture's
 * colours are display colours, decoded to linear to be mixed here.
 *
 * <p>Shadows both ways. A third ray, from the surface toward the sun, asks whether a body stands in the way; where one
 * does, the glints and the sun's share of the light the water scatters back are gone. A body under the water was lit by
 * its own picture as though the water were not there, so what the refracted ray brings back of it is dimmed by the
 * surface's transmission and by the water between it and the sun, sampled along the way up.
 *
 * @param mass     {@code float mass(vec3)}, the grid sampler the field also calls; it must be in the module
 * @param light    {@code vec3 light(vec3)}, the floor's light under a point ({@link FluidField#light}), or null for a
 *                 floor lit evenly; it must be in the module
 * @param wallLight {@code vec3 wallLight(vec3)}, the light on the pool's wall nearest a point
 *                  ({@link FluidField#wallLight}), or null for walls lit as a flat surface lets the sun through; it
 *                  must be in the module
 * @param bodyLight {@code vec4 bodyLight(vec3)}, the light on a body under the water ({@link FluidField#bodyLight}), or
 *                  null for a body dimmed evenly by the water over it; it must be in the module
 * @param restMass the mass of a node of rest fluid
 * @param around   what the rays meet past the surface, or null
 */
record WaterShading(Function mass, Function light, Function wallLight, Function bodyLight, double restMass,
                    int nx, int ny, int nz, SurfaceTechnique.Surroundings around) implements Shading {

    /** Samples into the water on the walk to what the refracted ray meets, and the farthest it reaches. */
    private static final int REACH_SAMPLES = 16;
    private static final double REACH = 2.5;

    /** How far off the surface, in nodes, a ray to the surroundings starts, so it does not meet the water it left. */
    private static final double LIFT = 0.5;

    /** A trace's distance at or past this met nothing: the sky. */
    private static final double SKY = 1e19;
    /** Samples of the water between a body under it and the sun. */
    private static final int SUN_SAMPLES = 10;

    /** Toward the sun: the key light the view has always had, so the water is lit from where it was. */
    private static final double[] SUN = normalise(0.575, 0.766, -0.287);
    /** Toward the sun, unit length: a copy. */
    static double[] sun() {
        return SUN.clone();
    }

    private static final double[] SUN_COLOUR = {3.2, 3.0, 2.7};

    private static final double[] ZENITH = {0.16, 0.27, 0.48};
    private static final double[] HORIZON = {0.62, 0.70, 0.78};
    private static final double[] GROUND = {0.035, 0.04, 0.05};

    /** The tiles, and the grout between them, in linear light; and tiles along each side of the floor. */
    private static final double[] TILE = {0.42, 0.64, 0.70};
    private static final double[] GROUT = {0.16, 0.22, 0.25};
    private static final int TILES = 8;
    /** The grout's share of a tile's width. */
    private static final double GROUT_WIDTH = 0.07;

    /** How much of the sun's light a tile gives back toward the eye, and the sky's light that reaches the tiles. */
    private static final double DIFFUSE = 0.32;
    private static final double[] AMBIENT = {0.05, 0.075, 0.09};

    /**
     * How much of the scene's colour deep water scatters back. Water scatters little, so a deep pool is dark and
     * saturated, and the contrast with a pale thin sheet is what shows the depth.
     */
    private static final double SCATTER = 0.35;

    /** Reflectance of water seen straight on: {@code ((1.33 − 1) / (1.33 + 1))²}. */
    private static final double F0 = 0.02;

    /** Air over water, for the refracted ray. */
    private static final double ETA = 1.0 / 1.33;

    /**
     * Absorption per world unit, red the most, about as clear as a tank of water a few tens of centimetres deep looks:
     * the floor and the walls are what tell the depth, and water that hid them would read as blue glass. The light on
     * its way down to the floor ({@link Caustics}) is absorbed by the same.
     */
    static final double[] CLEAR_ABSORB = {1.4, 0.45, 0.22};

    private static final double EXPOSURE = 1.1;

    @Override
    public String id() {
        return "water(" + restMass + "," + nx + "," + ny + "," + nz + (light == null ? "" : ",lit")
                + (around == null ? "" : "," + around.trace().name()) + ")";
    }

    @Override
    public boolean usesLights() {
        return true;
    }

    @Override
    public Expr shade(ShadingPoint point, Bindings b) {
        Expr n = b.bind("n", point.normal());
        Expr v = b.bind("v", point.view());
        Expr sun = around == null ? vec(SUN) : Ir.v3(around.sunX(), around.sunY(), around.sunZ());
        double sunUp = around == null ? SUN[1] : around.sunY();
        double cell = FluidField.cell(nx, ny, nz);
        double lift = LIFT * cell;

        Expr cosView = b.bind("cosView", Ir.clamp(Ir.dot(n, v), Ir.f(0), Ir.f(1)));
        Expr fresnel = b.bind("fresnel",
                Ir.add(Ir.f(F0), Ir.mul(Ir.f(1 - F0), pow(Ir.sub(Ir.f(1), cosView), Ir.f(5)))));

        // The sky in the mirror.
        Expr reflected = b.bind("reflected", Ir.call(MathFn.REFLECT, Ir.V3, Ir.neg(v), n));
        Expr start = b.bind("start", point.position());
        Expr mirror = b.bind("mirror", around == null ? sky(reflected)
                : linear(Ir.xyz(new Expr.Call(around.trace(), List.of(
                        Ir.add(start, Ir.scale(n, Ir.f(lift))), reflected)))));

        // The sun, twice: a tight lobe for the glints and a broad one for the sheen around them.
        Expr half = b.bind("halfway", Expr.MathCall.normalize(Ir.add(sun, v)));
        Expr cosHalf = b.bind("cosHalf", Ir.max(Ir.dot(n, half), Ir.f(0)));
        Expr lobes = Ir.add(Ir.mul(pow(cosHalf, Ir.f(400)), Ir.f(6.0)), Ir.mul(pow(cosHalf, Ir.f(40)), Ir.f(0.25)));
        Expr facing = Ir.call(MathFn.SMOOTHSTEP, Ir.F32, Ir.f(0), Ir.f(0.1), Ir.dot(n, sun));
        // With surroundings, whether the sun reaches this point of the surface or a body above it stands in the way.
        Expr lit = around == null ? Ir.f(1) : b.bind("lit", Ir.step(Ir.f(SKY), Ir.w(new Expr.Call(around.trace(),
                List.of(Ir.add(start, Ir.scale(n, Ir.f(lift))), sun)))));
        Expr glint = b.bind("glint", Ir.mul(Ir.mul(Ir.mul(lobes, facing), lit), fresnelAt(Ir.dot(v, half))));

        // Into the water, to the tiles: where the ray leaves the lined box, the nearest of its three far planes.
        Expr into = b.bind("into", Ir.call(MathFn.REFRACT, Ir.V3, Ir.neg(v), n, Ir.f(ETA)));
        Expr under = b.bind("under", Ir.sub(start, Ir.scale(n, Ir.f(lift))));
        double[] inner = {(nx - 1) * cell / 2 - Caustics.LINING * cell, (ny - 1) * cell / 2 - Caustics.LINING * cell,
                (nz - 1) * cell / 2 - Caustics.LINING * cell};
        Expr ahead = b.bind("ahead", Ir.step(Ir.zero(Ir.V3), into));
        Expr toward = b.bind("toward", Ir.sub(Ir.scale(ahead, Ir.f(2)), splat(1)));
        Expr wall = b.bind("wall", Ir.mul(vec(inner), toward));
        Expr away = b.bind("away", Ir.div(Ir.sub(wall, under), Ir.add(into, Ir.scale(toward, Ir.f(1e-6)))));
        Expr tileAt = b.bind("tileAt", Ir.max(Ir.min(Ir.x(away), Ir.min(Ir.y(away), Ir.z(away))), Ir.f(0)));
        Expr tiled = b.bind("tiled", Ir.add(under, Ir.scale(into, tileAt)));
        // Which plane: the floor (or the top), else the nearer of the walls; and its normal, facing the water.
        Expr onFloor = b.bind("onFloor", Ir.step(Ir.y(away), Ir.min(Ir.x(away), Ir.z(away))));
        Expr onX = b.bind("onX", Ir.mul(Ir.sub(Ir.f(1), onFloor), Ir.step(Ir.x(away), Ir.z(away))));
        Expr onZ = Ir.mul(Ir.sub(Ir.f(1), onFloor), Ir.sub(Ir.f(1), onX));
        Expr facingIn = b.bind("facingIn", Ir.mul(Ir.v3(onX, onFloor, onZ), Ir.neg(toward)));

        // The tiles: a grid of TILES along the floor's side, grout wherever a line of it crosses the plane.
        double tile = 2 * inner[0] / TILES;
        Expr across = Ir.call(MathFn.FRACT, Ir.V3, Ir.scale(Ir.add(tiled, vec(inner)), Ir.f(1 / tile)));
        Expr edge = Ir.scale(Ir.abs(Ir.sub(across, splat(0.5))), Ir.f(2));
        Expr lines = Ir.mul(Ir.call(MathFn.SMOOTHSTEP, Ir.V3, splat(1 - 2 * GROUT_WIDTH), splat(1 - GROUT_WIDTH),
                edge), Ir.sub(splat(1), Ir.abs(facingIn)));
        Expr grout = b.bind("grout", Ir.max(Ir.x(lines), Ir.max(Ir.y(lines), Ir.z(lines))));
        Expr albedo = Ir.mix(vec(TILE), vec(GROUT), Ir.broadcast(grout, Ir.V3));

        // The light on them, against the open sun's on a floor: the floor's from the map, or what a flat surface lets
        // through; the walls', the sun as a flat surface bends it, on the walls that face it, through about half the
        // pool's depth of water.
        Expr bent = b.bind("bent", Ir.call(MathFn.REFRACT, Ir.V3, Ir.neg(sun), Ir.v3(0, 1, 0), Ir.f(ETA)));
        Expr through = b.bind("through", Expr.MathCall.exp(Ir.neg(Ir.scale(vec(CLEAR_ABSORB), Ir.f(inner[1])))));
        Expr floorLight = light != null ? new Expr.Call(light, List.of(tiled)) : Ir.scale(through, Ir.f(1 - F0));
        // The walls' traced light is against the open sun square to them; the floor's, against it on the floor.
        Expr walls = wallLight != null
                ? Ir.scale(new Expr.Call(wallLight, List.of(tiled)), Ir.f(1 / Math.max(sunUp, 0.05)))
                : Ir.scale(through, Ir.mul(Ir.f((1 - F0) / Math.max(sunUp, 0.05)),
                        Ir.max(Ir.dot(facingIn, Ir.neg(bent)), Ir.f(0))));
        Expr sunOn = Ir.scale(Ir.mix(walls, floorLight, Ir.broadcast(onFloor, Ir.V3)), Ir.f(sunUp));
        Expr tiles = b.bind("tiles", Ir.mul(albedo, Ir.add(Ir.mul(Ir.scale(vec(SUN_COLOUR), Ir.f(DIFFUSE)), sunOn),
                vec(AMBIENT))));

        // With surroundings, a body under the water nearer than the tiles is what shows instead.
        Expr seen = around == null ? null : b.bind("seen", new Expr.Call(around.trace(), List.of(under, into)));
        Expr reach = around == null ? tileAt : b.bind("reach", Ir.min(Ir.w(seen), tileAt));
        Expr behind = around == null ? tiles
                : Ir.mix(tiles, Ir.mul(linear(Ir.xyz(seen)), relit(b, Ir.add(under, Ir.scale(into, Ir.w(seen))),
                        sun, sunUp)), Ir.broadcast(Ir.step(Ir.w(seen), Ir.sub(tileAt, Ir.f(lift))), Ir.V3));

        // How much water is between, in world units of rest fluid.
        Expr spacing = b.bind("spacing", Ir.div(Ir.min(reach, Ir.f(REACH)), Ir.f(REACH_SAMPLES)));
        Expr depth = Ir.f(0);
        for (int k = 0; k < REACH_SAMPLES; k++) {
            Expr at = Ir.add(start, Ir.scale(into, Ir.mul(spacing, Ir.f(k + 0.5))));
            depth = Ir.add(depth, b.bind("fill", fill(at)));
        }
        Expr thickness = b.bind("thickness", Ir.mul(depth, spacing));
        Expr transmitted = b.bind("transmitted",
                Expr.MathCall.exp(Ir.neg(Ir.scale(vec(CLEAR_ABSORB), thickness))));

        // What the water lets through from behind it, and the colour it scatters back in place of what it took.
        Expr scatter = Ir.scale(pow(point.albedo(), Ir.broadcast(Ir.f(2.2), Ir.V3)), Ir.f(SCATTER));
        Expr wrap = Ir.clamp(Ir.div(Ir.add(Ir.dot(n, sun), Ir.f(0.4)), Ir.f(1.4)), Ir.f(0), Ir.f(1));
        Expr lightIn = Ir.add(Ir.mul(Ir.mul(wrap, lit), Ir.f(0.9)), Ir.f(0.25));
        Expr body = b.bind("body", Ir.add(Ir.mul(transmitted, behind),
                Ir.scale(Ir.mul(Ir.sub(Ir.broadcast(Ir.f(1), Ir.V3), transmitted), scatter), lightIn)));

        Expr radiance = b.bind("radiance", Ir.add(
                Ir.mix(body, mirror, Ir.broadcast(fresnel, Ir.V3)), Ir.mul(Ir.broadcast(glint, Ir.V3), vec(SUN_COLOUR))));
        return display(radiance, b);
    }

    /**
     * The mass at {@code at} as a fraction of rest, and none outside the box: the sampler holds a point outside to
     * the nearest face, which past a wall would count the water at the wall again for every sample beyond it.
     */
    private Expr fill(Expr at) {
        double cell = FluidField.cell(nx, ny, nz);
        Expr extent = Ir.v3((nx - 1) * cell / 2, (ny - 1) * cell / 2, (nz - 1) * cell / 2);
        Expr beyond = Ir.sub(Ir.abs(at), extent);
        Expr farthest = Ir.max(Ir.x(beyond), Ir.max(Ir.y(beyond), Ir.z(beyond)));
        Expr inside = Ir.step(farthest, Ir.f(0));
        Expr fraction = Ir.clamp(Ir.div(new Expr.Call(mass, List.of(at)), Ir.f(restMass)), Ir.f(0), Ir.f(1.5));
        return Ir.mul(fraction, inside);
    }

    /**
     * What to make of the light a body's picture gave it at {@code at}, under the water, to have the water's: a factor
     * on its linear colour. Its picture lit it with a share {@code a} from everywhere and the rest from the sun as the
     * face's cosine to it, all as display values; under the water the share from everywhere comes through the water over
     * it ({@link #underWater}), and the sun's is what {@link Caustics} landed on that face, waves and all. Without that
     * light, the water over it dims the whole evenly.
     */
    private Expr relit(Bindings b, Expr at, Expr sun, double sunUp) {
        Expr through = b.bind("overBody", underWater(b, at, sun, sunUp));
        if (bodyLight == null) {
            return through;
        }
        double a = around.ambient();
        Expr onFace = b.bind("onFace", new Expr.Call(bodyLight, List.of(at)));
        Expr wet = Ir.add(Ir.scale(through, Ir.f(a)), Ir.scale(Ir.xyz(onFace), Ir.f(1 - a)));
        Expr dry = Ir.add(Ir.f(a), Ir.mul(Ir.f(1 - a), Ir.w(onFace)));
        return pow(Ir.div(Ir.max(wet, splat(0)), Ir.broadcast(dry, Ir.V3)), splat(2.2));
    }

    /**
     * What is left of the light on a body at {@code at}, under the water: the surface's transmission, and what the water
     * between it and the sun absorbs, measured by walking toward the sun as far as the top of the grid's box. The body's
     * picture lit it as though there were no water; this is the share of that which gets through.
     */
    private Expr underWater(Bindings b, Expr at, Expr sun, double sunUp) {
        double cell = FluidField.cell(nx, ny, nz);
        double top = (ny - 1) * cell / 2;
        Expr from = b.bind("litFrom", at);
        Expr toTop = b.bind("toTop", Ir.clamp(Ir.div(Ir.sub(Ir.f(top), Ir.y(from)), Ir.f(Math.max(sunUp, 0.05))),
                Ir.f(0), Ir.f(REACH)));
        Expr step = b.bind("sunStep", Ir.div(toTop, Ir.f(SUN_SAMPLES)));
        Expr water = Ir.f(0);
        for (int k = 0; k < SUN_SAMPLES; k++) {
            water = Ir.add(water, b.bind("above", fill(Ir.add(from, Ir.scale(sun, Ir.mul(step, Ir.f(k + 0.5)))))));
        }
        Expr crossed = b.bind("crossed", Ir.mul(water, step));
        return Ir.scale(Expr.MathCall.exp(Ir.neg(Ir.scale(vec(CLEAR_ABSORB), crossed))), Ir.f(1 - F0));
    }

    /** The sky along {@code direction}: zenith to horizon above, a dark ground below, softly joined at the line. */
    private static Expr sky(Expr direction) {
        Expr up = Ir.y(direction);
        Expr height = Ir.call(MathFn.SMOOTHSTEP, Ir.F32, Ir.f(0), Ir.f(0.7), up);
        Expr above = Ir.mix(vec(HORIZON), vec(ZENITH), Ir.broadcast(height, Ir.V3));
        Expr overGround = Ir.call(MathFn.SMOOTHSTEP, Ir.F32, Ir.f(-0.12), Ir.f(0.02), up);
        return Ir.mix(vec(GROUND), above, Ir.broadcast(overGround, Ir.V3));
    }

    /** A display colour, as another technique draws it, to linear light. */
    private static Expr linear(Expr colour) {
        return pow(Ir.max(colour, splat(0)), splat(2.2));
    }

    private static Expr fresnelAt(Expr cosine) {
        Expr c = Ir.clamp(cosine, Ir.f(0), Ir.f(1));
        return Ir.add(Ir.f(F0), Ir.mul(Ir.f(1 - F0), pow(Ir.sub(Ir.f(1), c), Ir.f(5))));
    }

    /**
     * Linear radiance to what a UNORM target should hold: exposed, through a filmic curve (Narkowicz's fit of ACES)
     * so highlights roll off instead of clipping, then to display gamma.
     */
    private static Expr display(Expr radiance, Bindings b) {
        Expr x = b.bind("exposed", Ir.scale(radiance, Ir.f(EXPOSURE)));
        Expr numerator = Ir.mul(x, Ir.add(Ir.scale(x, Ir.f(2.51)), splat(0.03)));
        Expr denominator = Ir.add(Ir.mul(x, Ir.add(Ir.scale(x, Ir.f(2.43)), splat(0.59))), splat(0.14));
        Expr mapped = Ir.clamp(Ir.div(numerator, denominator), splat(0), splat(1));
        return pow(mapped, splat(1 / 2.2));
    }

    private static Expr pow(Expr base, Expr exponent) {
        return Ir.call(MathFn.POW, base.type(), base, exponent);
    }

    private static Expr splat(double value) {
        return Ir.broadcast(Ir.f(value), Ir.V3);
    }

    private static Expr vec(double[] c) {
        return Ir.v3(c[0], c[1], c[2]);
    }

    private static double[] normalise(double x, double y, double z) {
        double length = Math.sqrt(x * x + y * y + z * z);
        return new double[] {x / length, y / length, z / length};
    }
}
