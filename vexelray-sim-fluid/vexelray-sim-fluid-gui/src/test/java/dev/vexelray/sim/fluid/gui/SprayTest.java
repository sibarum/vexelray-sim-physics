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
 * The spray picked beside the light: still water throws none, a particle well clear of the surface is a drop where it
 * is, and past the cap the rest are cut off. And the technique's two stages lower and pass the validator.
 */
class SprayTest {

    private static final int N = 40;
    private static final int DEPTH = 14;
    private static final int PPC = 8;
    private static final double CELL = 1.0 / (N - 1);
    /** Drops let go well above the water, on a lattice three nodes apart so no two share a node's mass. */
    private static final int SIDE = 5;
    private static final float HIGH = Flip3.WALL + DEPTH + 10;

    @Test
    void stillWaterThrowsNoSpray() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = water(context, 0);
             Caustics light = water.caustics(1, 128, 384, Spray.CAP)) {
            light.run(0, 1, 0, 1, null, CELL);
            float[] spray = light.drops();
            System.out.printf("still water: %d drops%n", (int) spray[0]);
            assertEquals(0, (int) spray[0], "drops picked from still water");
        }
    }

    @Test
    void particlesClearOfTheSurfaceAreDropsWhereTheyAre() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        int drops = SIDE * SIDE;
        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = water(context, drops);
             Caustics light = water.caustics(1, 128, 384, Spray.CAP)) {
            light.run(0, 1, 0, 1, null, CELL);
            float[] spray = light.drops();
            assertEquals(drops, (int) spray[0], "drops picked");
            for (int d = 0; d < drops; d++) {
                float y = spray[1 + Spray.DROP * d + 1];
                // A step's fall at most from where it was let go: a drop is the particle, where the step has it.
                assertTrue(Math.abs(y - HIGH) < 0.1, "drop " + d + " at height " + y + ", let go at " + HIGH);
            }
        }
    }

    @Test
    void pastTheCapTheRestAreCutOff() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = water(context, SIDE * SIDE);
             Caustics light = water.caustics(1, 128, 384, 10)) {
            light.run(0, 1, 0, 1, null, CELL);
            assertEquals(10, (int) light.drops()[0], "drops kept at a cap of 10");
            assertEquals(Caustics.words(N, N, N, 128) + Spray.words(10), light.words(), "words kept");
            // Run again: the counter starts from nothing each time, so the number is the same, not doubled.
            light.run(0, 1, 0, 1, null, CELL);
            assertEquals(10, (int) light.drops()[0], "drops kept on a second run");
        }
    }

    @Test
    void theTechniquesStagesLower() {
        SurfaceTechnique.Grid grid = new SurfaceTechnique.Grid(N, N, N, 1, Caustics.MAP, Spray.CAP);
        SprayTechnique spray = new SprayTechnique(grid, null, 1.2, 0.05, 60, new double[] {0, 1, 0});
        assertTrue(spray.vertexSpirv().length > 0, "vertex stage");
        assertTrue(spray.fragmentSpirv().length > 0, "fragment stage");
    }

    /** Still water a step after loading, and {@code drops} particles well above it, each alone. */
    private static ParticleSimulation3 water(GpuContext context, int drops) {
        int inside = N - 3;
        int count = inside * DEPTH * inside * PPC + drops;
        float[][] at = new float[3][count];
        Random random = new Random(1);
        int p = 0;
        for (int layer = 0; layer < inside; layer++) {
            for (int row = 0; row < DEPTH; row++) {
                for (int col = 0; col < inside; col++) {
                    for (int s = 0; s < PPC; s++, p++) {
                        at[0][p] = Flip3.WALL + col + ((s & 1) + 0.25f + 0.5f * random.nextFloat()) / 2;
                        at[1][p] = Flip3.WALL + row + (((s >> 1) & 1) + 0.25f + 0.5f * random.nextFloat()) / 2;
                        at[2][p] = Flip3.WALL + layer + (((s >> 2) & 1) + 0.25f + 0.5f * random.nextFloat()) / 2;
                    }
                }
            }
        }
        for (int d = 0; d < drops; d++, p++) {
            at[0][p] = 10.5f + 3 * (d % SIDE);
            at[1][p] = HIGH;
            at[2][p] = 10.5f + 3 * (d / SIDE);
        }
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
}
