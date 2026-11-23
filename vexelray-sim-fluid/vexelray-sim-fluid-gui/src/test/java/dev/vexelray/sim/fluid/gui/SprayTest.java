package dev.vexelray.sim.fluid.gui;

import dev.supirvast.vastir.build.Body;
import dev.supirvast.vastir.core.Buffer;
import dev.supirvast.vastir.core.Expr;
import dev.supirvast.vastir.core.Function;
import dev.supirvast.vastir.core.LocalVar;
import dev.supirvast.vastir.tools.Accelerator;
import dev.supirvast.vastir.tools.GpuContext;
import dev.supirvast.vastir.tools.KernelColumn;
import dev.supirvast.vastir.tools.KernelHandle;
import dev.supirvast.vastir.tools.KernelSpec;
import dev.supirvast.vastir.tools.ResidentBuffer;
import dev.supirvast.vastir.type.Type;
import org.junit.jupiter.api.Test;

import java.util.List;

import static dev.supirvast.vastir.build.Body.F32;
import static dev.supirvast.vastir.build.Body.add;
import static dev.supirvast.vastir.build.Body.eq;
import static dev.supirvast.vastir.build.Body.f;
import static dev.supirvast.vastir.build.Body.i;
import static dev.supirvast.vastir.build.Body.mul;
import static dev.supirvast.vastir.build.Body.sub;
import static dev.supirvast.vastir.build.Body.v;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * The spray on the device: which particles it gathers and what it keeps of them ({@link Spray#splat}), and the slab its
 * drawing lays down ({@link Spray#slab}), run as a kernel and laid slab over slab as the drawing's blending does, against
 * Beer–Lambert.
 */
class SprayTest {

    private static final int NODES = BubblesTest.N * BubblesTest.N * BubblesTest.N;

    @Test
    void stillWaterThrowsNoSpray() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = BubblesTest.water(context, 0, 0);
             Caustics light = water.caustics(1, 128, 384, BubblesTest.CAP)) {
            for (int k = 0; k < 10; k++) {
                BubblesTest.run(light, BubblesTest.STEP);
            }
            float[] spray = light.shownSpray();
            assertEquals(0, spray[0], "particles counted as spray over still water");
            double total = 0;
            for (int k = 0; k < NODES; k++) {
                total += spray[Spray.HEADER + Spray.CHANNELS * k];
            }
            assertEquals(0, total, "nothing kept");
        }
    }

    @Test
    void aClutchThrownClearIsKeptAsWhatItHidesAndWhichWayItFlies() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = BubblesTest.water(context, 0, 9);
             Caustics light = water.caustics(1, 128, 384, BubblesTest.CAP)) {
            BubblesTest.run(light, BubblesTest.STEP);
            float[] spray = light.shownSpray();
            double beta = 0;
            double[] moving = new double[3];
            for (int k = 0; k < NODES; k++) {
                int at = Spray.HEADER + Spray.CHANNELS * k;
                beta += spray[at];
                for (int c = 0; c < 3; c++) {
                    moving[c] += spray[at + 1 + c];
                }
            }
            // Thrown up at 1 m/s, a step ago: drops the default size, as 1 m/s allows smaller (SprayOptics).
            double radius = SprayOptics.dropRadius(1);
            double each = 0.75 * SprayOptics.efficiency(radius, SprayOptics.PIXEL) / BubblesTest.PPC
                    / (radius / BubblesTest.CELL);
            double up = moving[1] / beta * BubblesTest.CELL;
            System.out.printf("nine particles thrown up: %.0f counted, β summed %.2f a node (%.2f expected), rising at "
                    + "%.2f m/s, sideways %.3f%n", spray[0], beta, 9 * each, up,
                    Math.hypot(moving[0], moving[2]) / beta * BubblesTest.CELL);
            assertEquals(9, spray[0], "each of the clutch, and nothing of the pool");
            assertEquals(9 * each, beta, 0.01 * 9 * each, "all of what they hide, kept");
            assertEquals(1, up, 0.05, "which way they fly");
            assertTrue(Math.hypot(moving[0], moving[2]) / beta * BubblesTest.CELL < 0.01, "and not sideways");
        }
    }

    @Test
    void aSlabOfSprayLaidSliceOverSliceLetsThroughWhatBeerLambertSays() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        int n = 12;
        int slabs = 20;
        double length = 0.5;
        double beta = 0.1;
        Buffer feed = new Buffer("feed", 0, F32);
        Buffer out = new Buffer("out", 1, F32);
        Body b = new Body();
        LocalVar c = b.let("c", new Expr.InvocationId());
        b.when(eq(v(c), i(0)), t -> {
            LocalVar through = t.let("through", f(1));
            LocalVar red = t.let("red", f(0));
            Expr[] d = {f(1), f(0), f(0)};
            Expr[] sun = {f(0), f(1), f(0)};
            // Back to front, as the slices are drawn: each over what is behind it.
            for (int k = slabs - 1; k >= 0; k--) {
                Expr[] p = {f(1 + (k + 0.5) * length), f(n / 2.0), f(n / 2.0)};
                Expr[] slab = Spray.slab(t, "s" + k, feed, 0, n, n, n, p, d, f(length), sun, f(1),
                        WaterShading.SUN_COLOUR, SprayTechnique.SHUTTER);
                LocalVar alpha = t.let("alpha" + k, slab[3]);
                t.set(red, add(mul(slab[0], v(alpha)), mul(v(red), sub(f(1), v(alpha)))));
                t.set(through, mul(v(through), sub(f(1), v(alpha))));
            }
            t.store(out, i(0), v(through));
            t.store(out, i(1), v(red));
            Expr[] one = Spray.slab(t, "one", feed, 0, n, n, n, new Expr[] {f(5), f(6), f(6)}, d, f(length), sun,
                    f(1), WaterShading.SUN_COLOUR, SprayTechnique.SHUTTER);
            t.store(out, i(2), one[0]);
        });
        Function kernel = new Function("slabs", new Type.FunctionType(Type.VOID, List.of()), b.finish());
        int words = Spray.CHANNELS * n * n * n;
        int[] fog = new int[words];
        for (int k = 0; k < n * n * n; k++) {
            fog[Spray.CHANNELS * k] = Float.floatToRawIntBits((float) beta);
            // Flying along the line of sight, fast: a uniform fog streaked is the same fog.
            fog[Spray.CHANNELS * k + 1] = Float.floatToRawIntBits((float) (beta * 300));
        }
        try (Accelerator accelerator = new Accelerator()) {
            KernelHandle handle = accelerator.register(new KernelSpec(kernel, List.of(
                    KernelColumn.output("feed", 0, F32).withLength(words),
                    KernelColumn.output("out", 1, F32).withLength(4)))).orElseThrow();
            ResidentBuffer onDevice = accelerator.allocate(F32, words);
            ResidentBuffer result = accelerator.allocate(F32, 4);
            onDevice.write(fog);
            handle.dispatch(List.of(onDevice, result), 1);
            int[] read = result.read();
            double through = Float.intBitsToFloat(read[0]);
            double red = Float.intBitsToFloat(read[1]);
            double light = Float.intBitsToFloat(read[2]);
            double expected = Math.exp(-beta * length * slabs);
            System.out.printf("%d slabs of β %.2f a node, %.1f nodes each: %.5f through, Beer–Lambert %.5f; its light "
                    + "%.4f, %.4f expected%n", slabs, beta, length, through, expected, red, light * (1 - expected));
            assertEquals(expected, through, 1e-4, "what gets through");
            assertEquals(light * (1 - expected), red, 1e-4, "its own light, as much as it hides");
            onDevice.close();
            result.close();
        }
    }

    @Test
    void theTechniquesStagesLower() {
        SurfaceTechnique.Grid grid = new SurfaceTechnique.Grid(BubblesTest.N, BubblesTest.N, BubblesTest.N, 1,
                Caustics.MAP, BubblesTest.CAP);
        SprayTechnique spray = new SprayTechnique(grid, null, 1.2, 0.05, 60, new double[] {0, 1, 0});
        assertTrue(spray.vertexSpirv().length > 0, "vertex stage");
        assertTrue(spray.fragmentSpirv().length > 0, "fragment stage");
    }
}
