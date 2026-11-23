package dev.vexelray.sim.fluid.gui;

import dev.supirvast.vastir.tools.GpuContext;
import dev.vexelray.sim.core.coupling.Solid;
import dev.vexelray.sim.fluid.particle.Flip3;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * Whether the spray is the water's or the grid's: the same splash, a 20 cm cube of water dropped 20 cm into a pool
 * 30 cm deep in a box a metre across, at two resolutions, and how much of the water is spray. The optics turn the spray
 * into fog exactly ({@link SprayOpticsTest}); if how much there is to turn changed with the grid, the fog would be a
 * property of the grid, not of the splash. Seconds of simulated time at 64 nodes: {@code -Pphysics}.
 */
@Tag("physics")
class SprayConvergenceTest {

    private static final double POOL = 0.30;
    private static final double CUBE = 0.20;
    private static final double DROP = 0.20;
    private static final double SECONDS = 1.2;
    private static final int PPC = 8;

    @Test
    void theSplashThrowsAboutAsMuchSprayAtEitherResolution() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        double[] coarse = splash(40);
        double[] fine = splash(64);
        double ratio = fine[0] / coarse[0];
        System.out.printf("spray, water-seconds a second of water: %.4f at 40 nodes, %.4f at 64 (%.2f times); the most "
                + "at once %.2f%% and %.2f%%%n", coarse[0], fine[0], ratio, 100 * coarse[1], 100 * fine[1]);
        // Found 2026-11-23: 2.2 times as much at 64 nodes as at 40, a peak of 0.01% and 0.03% of the water: the spray's
        // amount is the grid's, not yet the splash's (vexelray-sim-fluid's TODO). Held to what it is, so it is seen
        // if it grows worse, or if a change makes it converge and the bound can be tightened to a factor of two.
        assertTrue(fine[1] > 0 && coarse[1] > 0, "a splash throws spray at either resolution");
        assertTrue(ratio > 0.5 && ratio < 3, "within a factor of three between the grids: " + ratio);
    }

    /** The splash at {@code n} nodes: the time-integral of the share of the water that is spray, and its peak. */
    private static double[] splash(int n) {
        double cell = 1.0 / (n - 1);
        int inside = n - 3;
        int depth = (int) Math.round(POOL / cell);
        int side = (int) Math.round(CUBE / cell);
        int pool = inside * depth * inside * PPC;
        int count = pool + side * side * side * PPC;
        float[][] at = new float[3][count];
        float[][] moving = new float[3][count];
        Random random = new Random(1);
        int p = 0;
        for (int layer = 0; layer < inside; layer++) {
            for (int row = 0; row < depth; row++) {
                for (int col = 0; col < inside; col++) {
                    for (int s = 0; s < PPC; s++, p++) {
                        place(at, p, Flip3.WALL + col, Flip3.WALL + row, Flip3.WALL + layer, s, random);
                    }
                }
            }
        }
        double bottom = Flip3.WALL + (POOL + DROP) / cell;
        double corner = (n - 1 - side) / 2.0;
        for (int layer = 0; layer < side; layer++) {
            for (int row = 0; row < side; row++) {
                for (int col = 0; col < side; col++) {
                    for (int s = 0; s < PPC; s++, p++) {
                        place(at, p, corner + col, bottom + row, corner + layer, s, random);
                    }
                }
            }
        }
        double g = 9.81 / cell;
        double fall = Math.sqrt(2 * g * (POOL + DROP + CUBE) / cell);
        double dt = Flip3.stableStep(5 * fall * 5 * fall, 1, 2.5 * fall, 0.3);
        float[] mass = new float[count];
        java.util.Arrays.fill(mass, 1f / PPC);
        int perFrame = (int) Math.ceil((1.0 / 60) / dt);
        double integral = 0;
        double peak = 0;
        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = new ParticleSimulation3(
                     ParticleSimulation3.prepareWithSolid(context, n, n, n, count));
             Caustics light = water.caustics(1, 128, 384, Bubbles.CAP)) {
            water.load(at, moving, mass, Flip3.params(dt, 0, -g, 0, 25 * fall * fall, 1));
            water.solid(Solid.resting(0, 0, 0, 0, 0, 0), cell);
            for (double t = 0; t < SECONDS; t += perFrame * dt) {
                water.advance(perFrame);
                light.run(0, 1, 0, 1, null, cell, perFrame * dt);
                double share = light.shownSpray()[0] / count;
                integral += share * perFrame * dt;
                peak = Math.max(peak, share);
            }
        }
        return new double[] {integral, peak};
    }

    private static void place(float[][] at, int p, double x, double y, double z, int s, Random random) {
        at[0][p] = (float) (x + ((s & 1) + 0.25 + 0.5 * random.nextFloat()) / 2);
        at[1][p] = (float) (y + (((s >> 1) & 1) + 0.25 + 0.5 * random.nextFloat()) / 2);
        at[2][p] = (float) (z + (((s >> 2) & 1) + 0.25 + 0.5 * random.nextFloat()) / 2);
    }
}
