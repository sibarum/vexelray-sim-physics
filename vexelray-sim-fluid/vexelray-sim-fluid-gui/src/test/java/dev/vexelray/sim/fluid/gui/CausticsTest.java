package dev.vexelray.sim.fluid.gui;

import dev.supirvast.vastir.tools.GpuContext;
import dev.vexelray.sim.core.coupling.Solid;
import dev.vexelray.sim.fluid.particle.Flip3;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * The light still water lets onto the floor, traced on the GPU: even, where nothing focuses it, at what Fresnel and the
 * water's absorption leave of the open sun, but for the particles' grain; and none where a solid stands between the sun and the floor.
 */
class CausticsTest {

    private static final int N = 40;
    private static final int DEPTH = 14;
    private static final int PPC = 8;
    private static final double CELL = 1.0 / (N - 1);

    @Test
    void stillWaterLightsTheFloorEvenly() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = still(context);
             Caustics light = water.caustics(1, 128, 384)) {
            light.run(0, 1, 0, 1, null, CELL);
            float[] map = light.light();
            int m = light.map();
            for (int channel = 0; channel < 3; channel++) {
                double[] stats = stats(map, channel, m, m / 8, m - m / 8, m / 8, m - m / 8);
                double expected = (1 - 0.02)
                        * Math.exp(-WaterShading.CLEAR_ABSORB[channel] * FluidField.cell(N, N, N) * DEPTH);
                System.out.printf("channel %d: mean %.4f (expected about %.4f), spread %.4f%n", channel, stats[0],
                        expected, stats[1]);
                assertEquals(expected, stats[0], 0.1 * expected, "channel " + channel + "'s mean");
                // Even to within the particles' grain: a step after loading, the 3 × 3 smoothing lets through a spread of
                // about a sixth, which the drawn surface has too.
                assertTrue(stats[1] < 0.25 * stats[0], "channel " + channel + " is uneven: " + stats[1]);
            }
        }
    }

    @Test
    void aSolidOverTheWaterShadowsTheFloor() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = still(context);
             Caustics light = water.caustics(1, 128, 384)) {
            double middle = (N - 1) * CELL / 2;
            Solid box = Solid.resting(middle, (Flip3.WALL + DEPTH + 4) * CELL, middle, 0.15, 0.04, 0.15);
            light.run(0, 1, 0, 1, box, CELL);
            float[] map = light.light();
            int m = light.map();
            double under = stats(map, 1, m, m / 2 - 8, m / 2 + 8, m / 2 - 8, m / 2 + 8)[0];
            double beside = stats(map, 1, m, 4, 16, 4, 16)[0];
            System.out.printf("under the box %.4f, beside it %.4f%n", under, beside);
            assertTrue(under < 0.02 * beside, "light under the box: " + under + " against " + beside);
        }
    }

    /** What a run costs at the demos' size, printed: the pass is meant to be small beside a world step. */
    @Test
    void aRunIsCheap() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = still(context);
             Caustics light = water.caustics(1, Caustics.MAP, Caustics.PHOTONS)) {
            for (int k = 0; k < 10; k++) {
                light.run(0.35, 0.85, 0.4, 10, null, CELL);
            }
            light.light();
            int runs = 100;
            long start = System.nanoTime();
            for (int k = 0; k < runs; k++) {
                light.run(0.35, 0.85, 0.4, 10, null, CELL);
            }
            light.light();
            System.out.printf("a run: %.3f ms%n", (System.nanoTime() - start) / 1e6 / runs);
        }
    }

    /** Water at rest, a step taken so the grid holds it. */
    private static ParticleSimulation3 still(GpuContext context) {
        float[][] at = particles();
        int count = at[0].length;
        ParticleSimulation3 water = new ParticleSimulation3(
                ParticleSimulation3.prepareWithSolid(context, N, N, N, count));
        double gNodes = 9.81 / CELL;
        double fall = Math.sqrt(2 * gNodes * DEPTH);
        double dt = Flip3.stableStep(5 * fall * 5 * fall, 1, 2.5 * fall, 0.3);
        float[] mass = new float[count];
        java.util.Arrays.fill(mass, 1f / PPC);
        water.load(at, new float[3][count], mass, Flip3.params(dt, 0, -gNodes, 0, 25 * fall * fall, 1));
        water.solid(Solid.resting(0, 0, 0, 0, 0, 0), CELL);
        water.advance(1);
        return water;
    }

    private static float[][] particles() {
        int inside = N - 3;
        float[][] at = new float[3][inside * DEPTH * inside * PPC];
        Random random = new Random(1);
        int p = 0;
        for (int layer = 0; layer < inside; layer++) {
            for (int row = 0; row < DEPTH; row++) {
                for (int col = 0; col < inside; col++) {
                    for (int s = 0; s < PPC; s++, p++) {
                        at[0][p] = Flip3.WALL + col + (((s) & 1) + 0.25f + 0.5f * random.nextFloat()) / 2;
                        at[1][p] = Flip3.WALL + row + (((s >> 1) & 1) + 0.25f + 0.5f * random.nextFloat()) / 2;
                        at[2][p] = Flip3.WALL + layer + (((s >> 2) & 1) + 0.25f + 0.5f * random.nextFloat()) / 2;
                    }
                }
            }
        }
        return at;
    }

    /** The mean and standard deviation of a channel over texels {@code [c0, c1) × [r0, r1)}. */
    private static double[] stats(float[] map, int channel, int m, int c0, int c1, int r0, int r1) {
        double sum = 0;
        double squares = 0;
        int count = 0;
        for (int row = r0; row < r1; row++) {
            for (int col = c0; col < c1; col++) {
                double value = map[channel * m * m + row * m + col];
                sum += value;
                squares += value * value;
                count++;
            }
        }
        double mean = sum / count;
        return new double[] {mean, Math.sqrt(Math.max(squares / count - mean * mean, 0))};
    }
}
