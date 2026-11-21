package dev.vexelray.sim.fluid.gui;

import dev.supirvast.vastir.core.Buffer;
import dev.supirvast.vastir.core.Expr;
import dev.supirvast.vastir.core.Function;
import dev.supirvast.vastir.core.LocalVar;
import dev.supirvast.vastir.core.MathFn;
import dev.supirvast.vastir.core.Region;
import dev.supirvast.vastir.core.Statement;
import dev.supirvast.vastir.type.Type;
import dev.vexelray.ir.Ir;
import dev.vexelray.technique.sdf.SdfComposer;
import dev.vexelray.technique.sdf.SdfScene;

import java.util.ArrayList;
import java.util.List;

/**
 * The water's surface as a distance field that <b>reads the simulation's own grid</b>: {@code float sdf(vec3)},
 * handed to the ray-march in place of a compiled surface, whose geometry is the node mass the last step left in
 * a storage buffer.
 *
 * <h2>What it makes of a grid</h2>
 *
 * <p>The grid holds mass per node, not distance. The surface is where that mass crosses a fraction of what a node
 * of rest fluid holds, and the field is how far past it a point is, in mass, turned into world units. That is a
 * <em>bounded-gradient</em> estimate rather than a true distance: the mass rises from nothing to its rest value
 * across about one node, so a step of {@code (iso − mass) × cell ÷ rest} cannot overshoot the surface by more than
 * the kernel is wide, and the factor below takes a margin off that. A true signed distance would march faster
 * and need a pass of its own to make; this needs nothing but the buffer, which is what lets a picture of the
 * state read it where the kernels wrote it.
 *
 * <p>The grid is read through one function, {@code float mass(vec3)}, which the field calls and so does
 * {@link WaterShading}: the shading looks into the water behind the surface to see how much of it there is, and it
 * reads the same mass the march found the surface in.
 *
 * <h2>Where things are</h2>
 *
 * <p>Node {@code (i, j, k)} is at index {@code (k·ny + j)·nx + i}, one node apart. The box is centred on the world
 * origin and scaled so its longest side is two units across; the field outside it is the distance to the box, so
 * a ray that misses the water costs the steps to reach it and no more.
 *
 * <p>The grid's size, the rest mass and the threshold are baked into the shader as constants. They fix the
 * shader's <em>shape</em> — a different grid is a different pipeline — and none of them changes while a
 * simulation runs, so nothing is lost by it and every one of them is a literal the compiler can fold.
 */
final class FluidField {

    /** Where the grid buffer is bound: set 0, this binding. */
    static final int GRID_BINDING = 0;

    /** The name of the grid sampler, {@code float mass(vec3)}. */
    static final String MASS_FUNCTION = "mass";

    /**
     * How much of the gradient bound to keep. The mass climbs across about one node at a free surface and a
     * little faster against a wall, so a step of the whole estimate could just reach the surface and an
     * under-resolved one could step through a thin sheet; this holds back enough to make that a rounding error.
     */
    static final double SAFETY = 0.6;

    private FluidField() {
    }

    /** World units from one node to the next. */
    static double cell(int nx, int ny, int nz) {
        return 2.0 / (Math.max(nx, Math.max(ny, nz)) - 1);
    }

    /**
     * The fragment stage for {@code scene}, marching the water of an {@code nx × ny × nz} grid and lighting it as
     * water: {@link WaterShading} takes the place of the scene's own shading.
     *
     * @param restMass the mass of a node of rest fluid, which for particles of one fluid at {@code ppc} a cell is
     *                 their density times a cell's volume
     * @param iso      the fraction of {@code restMass} where the surface is; one half is where the interface of a
     *                 smoothed step sits
     * @param around   what the water's reflected and refracted rays meet past it, or null for the sky and a backdrop
     */
    static byte[] fragmentSpirv(SdfScene scene, int nx, int ny, int nz, double restMass, double iso, int map,
                                SurfaceTechnique.Surroundings around) {
        Function mass = mass(nx, ny, nz);
        Function light = map > 0 ? light(nx, ny, nz, map) : null;
        Function walls = map > 0 ? wallLight(nx, ny, nz, map) : null;
        Function bodyLight = map > 0 && around != null ? bodyLight(nx, ny, nz, map) : null;
        SdfScene lit = scene.withShading(new WaterShading(mass, light, walls, bodyLight, restMass, nx, ny, nz,
                around));
        List<Function> helpers = new ArrayList<>(List.of(mass));
        if (light != null) {
            helpers.add(light);
        }
        if (walls != null) {
            helpers.add(walls);
        }
        if (bodyLight != null) {
            helpers.add(bodyLight);
        }
        if (around != null) {
            helpers.add(around.trace());
        }
        return SdfComposer.fragmentSpirv(lit, sdf(SdfComposer.SDF_FUNCTION, mass, nx, ny, nz, restMass, iso), null,
                helpers);
    }

    /** The name of the floor's light sampler, {@code vec3 light(vec3)}. */
    static final String LIGHT_FUNCTION = "floorLight";

    /**
     * {@code vec3 light(vec3 p)}: the light on the floor under the world point {@code p}, red, green and blue, where 1 is
     * the open sun's: {@link Caustics}'s map, kept after the grid in the same buffer, bilinear between texels, held to
     * the map's edge.
     */
    static Function light(int nx, int ny, int nz, int map) {
        Buffer grid = new Buffer("grid", GRID_BINDING, Ir.F32);
        double cell = cell(nx, ny, nz);
        double spanX = nx - 1 - 2 * Caustics.LINING;
        double spanZ = nz - 1 - 2 * Caustics.LINING;
        List<Statement> body = new ArrayList<>();
        // The point in nodes, then in texels, whose centres are half a texel in.
        Expr qx = Ir.add(Ir.mul(Ir.x(Ir.POINT), Ir.f(1 / cell)), Ir.f((nx - 1) / 2.0 - Caustics.LINING));
        Expr qz = Ir.add(Ir.mul(Ir.z(Ir.POINT), Ir.f(1 / cell)), Ir.f((nz - 1) / 2.0 - Caustics.LINING));
        Expr mx = local(body, "mx", Ir.clamp(Ir.sub(Ir.mul(qx, Ir.f(map / spanX)), Ir.f(0.5)), Ir.f(0),
                Ir.f(map - 1.001)));
        Expr mz = local(body, "mz", Ir.clamp(Ir.sub(Ir.mul(qz, Ir.f(map / spanZ)), Ir.f(0.5)), Ir.f(0),
                Ir.f(map - 1.001)));
        Expr x0 = local(body, "lx0", floor(mx));
        Expr z0 = local(body, "lz0", floor(mz));
        Expr tx = local(body, "ltx", Ir.sub(mx, x0));
        Expr tz = local(body, "ltz", Ir.sub(mz, z0));
        Expr[] channel = new Expr[3];
        for (int c = 0; c < 3; c++) {
            double base = (double) nx * ny * nz + (double) c * map * map;
            Expr[] corner = new Expr[4];
            for (int k = 0; k < 4; k++) {
                Expr index = Ir.add(Ir.add(Ir.mul(Ir.add(z0, Ir.f(k >> 1)), Ir.f(map)), Ir.add(x0, Ir.f(k & 1))),
                        Ir.f(base));
                corner[k] = new Expr.BufferLoad(grid, new Expr.Convert(index, Type.int32()));
            }
            channel[c] = local(body, "light" + c,
                    Ir.mix(Ir.mix(corner[0], corner[1], tx), Ir.mix(corner[2], corner[3], tx), tz));
        }
        body.add(new Statement.Return(Ir.v3(channel[0], channel[1], channel[2])));
        return new Function(LIGHT_FUNCTION, new Type.FunctionType(Ir.V3, List.of(Ir.V3)), new Region(body));
    }

    /** The name of the walls' light sampler, {@code vec3 wallLight(vec3)}. */
    static final String WALL_LIGHT_FUNCTION = "wallLight";

    /**
     * {@code vec3 wallLight(vec3 p)}: the light {@link Caustics} let through the water onto the pool's wall nearest the
     * world point {@code p}, red, green and blue, where 1 is the open sun's on a wall square to it; bilinear between
     * texels, held to the map's edge.
     */
    static Function wallLight(int nx, int ny, int nz, int map) {
        Buffer grid = new Buffer("grid", GRID_BINDING, Ir.F32);
        double cell = cell(nx, ny, nz);
        double lining = Caustics.LINING;
        int size = Caustics.WALL_MAP;
        double span = Math.max(nx, nz) - 1 - 2 * lining;
        double rise = ny - 1 - lining;
        double wallsAt = Caustics.wallsOffset(nx, ny, nz, map);
        List<Statement> body = new ArrayList<>();
        Expr q = local(body, "wQ", Ir.add(Ir.scale(Ir.POINT, Ir.f(1.0 / cell)),
                Ir.v3((nx - 1) / 2.0, (ny - 1) / 2.0, (nz - 1) / 2.0)));
        // Which wall: the nearest of the four, by how far in the point is from each.
        Expr fromLowX = local(body, "wLx", Ir.sub(Ir.x(q), Ir.f(lining)));
        Expr fromHighX = local(body, "wHx", Ir.sub(Ir.f(nx - 1 - lining), Ir.x(q)));
        Expr fromLowZ = local(body, "wLz", Ir.sub(Ir.z(q), Ir.f(lining)));
        Expr fromHighZ = local(body, "wHz", Ir.sub(Ir.f(nz - 1 - lining), Ir.z(q)));
        Expr nearX = local(body, "wNx", Ir.min(fromLowX, fromHighX));
        Expr nearZ = local(body, "wNz", Ir.min(fromLowZ, fromHighZ));
        Expr onX = local(body, "wOnX", Ir.step(nearX, nearZ));
        Expr wall = local(body, "wWall", Ir.add(Ir.mul(onX, Ir.step(fromHighX, fromLowX)),
                Ir.mul(Ir.sub(Ir.f(1), onX), Ir.add(Ir.f(2), Ir.step(fromHighZ, fromLowZ)))));
        Expr along = Ir.mix(Ir.x(q), Ir.z(q), onX);
        Expr mu = local(body, "wMu", Ir.clamp(Ir.sub(Ir.mul(Ir.sub(along, Ir.f(lining)), Ir.f(size / span)),
                Ir.f(0.5)), Ir.f(0), Ir.f(size - 1.001)));
        Expr mv = local(body, "wMv", Ir.clamp(Ir.sub(Ir.mul(Ir.sub(Ir.y(q), Ir.f(lining)), Ir.f(size / rise)),
                Ir.f(0.5)), Ir.f(0), Ir.f(size - 1.001)));
        Expr u0 = local(body, "wU0", floor(mu));
        Expr v0 = local(body, "wV0", floor(mv));
        Expr tu = local(body, "wTu", Ir.sub(mu, u0));
        Expr tv = local(body, "wTv", Ir.sub(mv, v0));
        Expr[] channel = new Expr[3];
        for (int c = 0; c < 3; c++) {
            Expr base = Ir.add(Ir.mul(wall, Ir.f(size * size)), Ir.f(wallsAt + (double) c * 4 * size * size));
            Expr[] corner = new Expr[4];
            for (int k = 0; k < 4; k++) {
                Expr index = Ir.add(Ir.add(Ir.mul(Ir.add(v0, Ir.f(k >> 1)), Ir.f(size)), Ir.add(u0, Ir.f(k & 1))),
                        base);
                corner[k] = new Expr.BufferLoad(grid, new Expr.Convert(index, Type.int32()));
            }
            channel[c] = local(body, "wLight" + c,
                    Ir.mix(Ir.mix(corner[0], corner[1], tu), Ir.mix(corner[2], corner[3], tu), tv));
        }
        body.add(new Statement.Return(Ir.v3(channel[0], channel[1], channel[2])));
        return new Function(WALL_LIGHT_FUNCTION, new Type.FunctionType(Ir.V3, List.of(Ir.V3)), new Region(body));
    }

    /** The name of the solid's light sampler, {@code vec4 bodyLight(vec3)}. */
    static final String BODY_LIGHT_FUNCTION = "bodyLight";

    /**
     * {@code vec4 bodyLight(vec3 p)}: the light {@link Caustics} let through the water onto the solid's face at the
     * world point {@code p}, red, green and blue, where 1 is the open sun's on a face square to it; and, fourth, the
     * light that face would have from the sun with no water, the cosine between them. The solid and the sun are the ones
     * the light was traced for, kept with it. All zero where there was no solid.
     */
    static Function bodyLight(int nx, int ny, int nz, int map) {
        Buffer grid = new Buffer("grid", GRID_BINDING, Ir.F32);
        double cell = cell(nx, ny, nz);
        int paramsAt = Caustics.paramsOffset(nx, ny, nz, map);
        double facesAt = paramsAt + Caustics.PARAM_SLOT;
        int face = Caustics.FACE;
        List<Statement> body = new ArrayList<>();
        Expr[] p = new Expr[Caustics.PARAM_WORDS];
        for (int k = 0; k < p.length; k++) {
            p[k] = local(body, "bp" + k, new Expr.BufferLoad(grid, Ir.i(paramsAt + k)));
        }
        // The point in nodes, from the solid's centre, into its frame.
        Expr q = Ir.add(Ir.scale(Ir.POINT, Ir.f(1.0 / cell)), Ir.v3((nx - 1) / 2.0, (ny - 1) / 2.0, (nz - 1) / 2.0));
        Expr[] quaternion = {p[7], p[8], p[9], p[10]};
        Expr at = local(body, "bAt", turnBack(body, "bR", Ir.sub(q, Ir.v3(p[4], p[5], p[6])), quaternion));
        Expr half = local(body, "bHalf", Ir.max(Ir.v3(p[11], p[12], p[13]), Ir.v3(1e-6, 1e-6, 1e-6)));
        Expr out = local(body, "bOut", Ir.div(Ir.abs(at), half));
        // The face: the slab the point is farthest out on, for its size.
        Expr onX = local(body, "bOnX", Ir.mul(Ir.step(Ir.y(out), Ir.x(out)), Ir.step(Ir.z(out), Ir.x(out))));
        Expr onY = local(body, "bOnY", Ir.mul(Ir.sub(Ir.f(1), onX), Ir.step(Ir.z(out), Ir.y(out))));
        Expr onZ = local(body, "bOnZ", Ir.sub(Ir.sub(Ir.f(1), onX), onY));
        Expr outward = local(body, "bSide", Ir.step(Ir.zero(Ir.V3), at));
        Expr which = local(body, "bFace", Ir.add(Ir.add(Ir.mul(onX, Ir.x(outward)),
                Ir.mul(onY, Ir.add(Ir.f(2), Ir.y(outward)))), Ir.mul(onZ, Ir.add(Ir.f(4), Ir.z(outward)))));
        Expr across = Ir.div(at, half);
        Expr u = Ir.add(Ir.add(Ir.mul(onX, Ir.y(across)), Ir.mul(onY, Ir.z(across))), Ir.mul(onZ, Ir.x(across)));
        Expr w = Ir.add(Ir.add(Ir.mul(onX, Ir.z(across)), Ir.mul(onY, Ir.x(across))), Ir.mul(onZ, Ir.y(across)));
        Expr mu = local(body, "bMu", Ir.clamp(Ir.sub(Ir.mul(Ir.add(u, Ir.f(1)), Ir.f(face / 2.0)), Ir.f(0.5)),
                Ir.f(0), Ir.f(face - 1.001)));
        Expr mv = local(body, "bMv", Ir.clamp(Ir.sub(Ir.mul(Ir.add(w, Ir.f(1)), Ir.f(face / 2.0)), Ir.f(0.5)),
                Ir.f(0), Ir.f(face - 1.001)));
        Expr u0 = local(body, "bU0", floor(mu));
        Expr v0 = local(body, "bV0", floor(mv));
        Expr tu = local(body, "bTu", Ir.sub(mu, u0));
        Expr tv = local(body, "bTv", Ir.sub(mv, v0));
        Expr has = local(body, "bHas", p[Caustics.PARAM_WORDS - 1]);
        Expr[] channel = new Expr[3];
        for (int c = 0; c < 3; c++) {
            Expr base = Ir.add(Ir.mul(which, Ir.f(face * face)), Ir.f(facesAt + (double) c * 6 * face * face));
            Expr[] corner = new Expr[4];
            for (int k = 0; k < 4; k++) {
                Expr index = Ir.add(Ir.add(Ir.mul(Ir.add(v0, Ir.f(k >> 1)), Ir.f(face)), Ir.add(u0, Ir.f(k & 1))),
                        base);
                corner[k] = new Expr.BufferLoad(grid, new Expr.Convert(index, Type.int32()));
            }
            channel[c] = local(body, "bLight" + c, Ir.mul(has,
                    Ir.mix(Ir.mix(corner[0], corner[1], tu), Ir.mix(corner[2], corner[3], tu), tv)));
        }
        // The face's outward normal and the sun, both in the solid's frame.
        Expr normal = Ir.mul(Ir.v3(onX, onY, onZ), Ir.sub(Ir.scale(outward, Ir.f(2)), Ir.v3(1, 1, 1)));
        Expr sun = turnBack(body, "bS", Ir.v3(p[0], p[1], p[2]), quaternion);
        Expr dry = Ir.mul(has, Ir.max(Ir.dot(normal, sun), Ir.f(0)));
        body.add(new Statement.Return(Ir.v4(channel[0], channel[1], channel[2], dry)));
        return new Function(BODY_LIGHT_FUNCTION, new Type.FunctionType(Ir.V4, List.of(Ir.V3)), new Region(body));
    }

    /** {@code v} turned by the conjugate of the quaternion {@code (x, y, z, w)}: from the world's frame into the solid's. */
    private static Expr turnBack(List<Statement> body, String name, Expr vector, Expr[] q) {
        Expr v = local(body, name + "v", vector);
        Expr u = local(body, name + "u", Ir.v3(Ir.neg(q[0]), Ir.neg(q[1]), Ir.neg(q[2])));
        Expr c = local(body, name + "c", cross(u, v));
        return Ir.add(Ir.add(v, Ir.scale(c, Ir.mul(Ir.f(2), q[3]))), Ir.scale(cross(u, c), Ir.f(2)));
    }

    private static Expr cross(Expr a, Expr b) {
        return Ir.v3(Ir.sub(Ir.mul(Ir.y(a), Ir.z(b)), Ir.mul(Ir.z(a), Ir.y(b))),
                Ir.sub(Ir.mul(Ir.z(a), Ir.x(b)), Ir.mul(Ir.x(a), Ir.z(b))),
                Ir.sub(Ir.mul(Ir.x(a), Ir.y(b)), Ir.mul(Ir.y(a), Ir.x(b))));
    }

    /** The vertex stage that pairs with {@link #fragmentSpirv}: the fullscreen triangle that writes {@code vUv}. */
    static byte[] vertexSpirv() {
        return dev.supirvast.vastir.tools.Fullscreen.triangleVertexWithUvSpirv();
    }

    /**
     * {@code float mass(vec3 p)}: the node mass at a world point, trilinear between the eight nodes around it. The
     * point is held to the box first, so a point outside reads the nearest face and never past the buffer.
     */
    static Function mass(int nx, int ny, int nz) {
        Buffer grid = new Buffer("grid", GRID_BINDING, Ir.F32);
        double cell = cell(nx, ny, nz);
        List<Statement> body = new ArrayList<>();

        // The node coordinates of the point: the world point over the node spacing, from the box's own corner.
        Expr q = Ir.add(Ir.scale(Ir.POINT, Ir.f(1.0 / cell)),
                Ir.v3((nx - 1) / 2.0, (ny - 1) / 2.0, (nz - 1) / 2.0));
        Expr qx = local(body, "qx", Ir.clamp(Ir.x(q), Ir.f(0), Ir.f(nx - 1)));
        Expr qy = local(body, "qy", Ir.clamp(Ir.y(q), Ir.f(0), Ir.f(ny - 1)));
        Expr qz = local(body, "qz", Ir.clamp(Ir.z(q), Ir.f(0), Ir.f(nz - 1)));

        // The node at or below, the one above (held at the edge), and how far between.
        Expr x0 = local(body, "x0", floor(qx));
        Expr y0 = local(body, "y0", floor(qy));
        Expr z0 = local(body, "z0", floor(qz));
        Expr x1 = local(body, "x1", Ir.min(Ir.add(x0, Ir.f(1)), Ir.f(nx - 1)));
        Expr y1 = local(body, "y1", Ir.min(Ir.add(y0, Ir.f(1)), Ir.f(ny - 1)));
        Expr z1 = local(body, "z1", Ir.min(Ir.add(z0, Ir.f(1)), Ir.f(nz - 1)));
        Expr tx = local(body, "tx", Ir.sub(qx, x0));
        Expr ty = local(body, "ty", Ir.sub(qy, y0));
        Expr tz = local(body, "tz", Ir.sub(qz, z0));

        // Eight node masses, blended along x, then y, then z: trilinear, so the field is continuous and its
        // gradient — which is the surface's normal — has no seams at the cell faces.
        Expr rho = Ir.mix(
                Ir.mix(Ir.mix(node(grid, x0, y0, z0, nx, ny), node(grid, x1, y0, z0, nx, ny), tx),
                        Ir.mix(node(grid, x0, y1, z0, nx, ny), node(grid, x1, y1, z0, nx, ny), tx), ty),
                Ir.mix(Ir.mix(node(grid, x0, y0, z1, nx, ny), node(grid, x1, y0, z1, nx, ny), tx),
                        Ir.mix(node(grid, x0, y1, z1, nx, ny), node(grid, x1, y1, z1, nx, ny), tx), ty),
                tz);
        body.add(new Statement.Return(rho));
        return new Function(MASS_FUNCTION, new Type.FunctionType(Ir.F32, List.of(Ir.V3)), new Region(body));
    }

    /** The field over {@code mass}, which has to be in the module beside it. */
    static Function sdf(String name, Function mass, int nx, int ny, int nz, double restMass, double iso) {
        double cell = cell(nx, ny, nz);

        // Negative inside the water, as every distance here is: the surface is where the mass is the threshold.
        Expr water = Ir.mul(Ir.sub(Ir.f(iso * restMass), new Expr.Call(mass, List.of(Ir.POINT))),
                Ir.f(SAFETY * cell / restMass));

        // The box, so that outside it the field is the way in and nothing the grid says can be heard.
        Expr half = Ir.v3((nx - 1) * cell / 2, (ny - 1) * cell / 2, (nz - 1) * cell / 2);
        Expr beyond = Ir.sub(Ir.abs(Ir.POINT), half);
        Expr outside = Ir.length(Ir.max(beyond, Ir.zero(Ir.V3)));
        Expr inside = Ir.min(Ir.max(Ir.x(beyond), Ir.max(Ir.y(beyond), Ir.z(beyond))), Ir.f(0));
        Expr box = Ir.add(outside, inside);

        return new Function(name, new Type.FunctionType(Ir.F32, List.of(Ir.V3)),
                Region.of(new Statement.Return(Ir.max(box, water))));
    }

    /** The mass at node {@code (x, y, z)}, whose coordinates are whole numbers held in floats. */
    private static Expr node(Buffer grid, Expr x, Expr y, Expr z, int nx, int ny) {
        Expr index = Ir.add(Ir.mul(Ir.add(Ir.mul(z, Ir.f(ny)), y), Ir.f(nx)), x);
        return new Expr.BufferLoad(grid, new Expr.Convert(index, Type.int32()));
    }

    private static Expr floor(Expr v) {
        return Ir.call(MathFn.FLOOR, Ir.F32, v);
    }

    /** Declare a local at the top of the body and read it back: the value is computed once, however often used. */
    private static Expr local(List<Statement> body, String name, Expr value) {
        LocalVar variable = new LocalVar(name, value.type());
        body.add(new Statement.DeclareVar(variable, value));
        return new Expr.Read(variable);
    }
}
