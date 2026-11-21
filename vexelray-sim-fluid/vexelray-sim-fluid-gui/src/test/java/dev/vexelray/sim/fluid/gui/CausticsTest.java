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
    private static final int WALL = (int) Flip3.WALL;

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
                // Even to within the particles' grain: a step after loading, the grid smoothed once and the heights
                // 3 × 3 let through a spread of about a twenty-fifth, which the drawn surface has too.
                assertTrue(stats[1] < 0.08 * stats[0], "channel " + channel + " is uneven: " + stats[1]);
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

    /**
     * A box half in still water, the sun to one side: the face under the water toward the sun has what a flat surface
     * lets through at the angle the water bends it to, less what the water on the way takes, and the face away from the
     * sun has none.
     */
    @Test
    void theWaterLightsTheFaceOfABoxUnderItThatFacesTheSun() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        double[] sun = {0.35, 0.85, 0.4};
        double length = Math.sqrt(sun[0] * sun[0] + sun[1] * sun[1] + sun[2] * sun[2]);
        for (int a = 0; a < 3; a++) {
            sun[a] /= length;
        }
        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = still(context);
             Caustics light = water.caustics(1, 128, 768)) {
            double middle = (N - 1) * CELL / 2;
            Solid box = Solid.resting(middle, (Flip3.WALL + DEPTH) * CELL, middle, 6 * CELL, 3 * CELL, 6 * CELL);
            // In the water as well, as a floating body is: the grid under it is empty, and its surface is not there.
            water.solid(box, CELL);
            water.advance(1);
            light.run(sun[0], sun[1], sun[2], 1, box, CELL);
            float[] faces = light.faceLight();
            int f = Caustics.FACE;
            // Face +x is the second; across it, u runs along y and v along z. The lower half is under the water.
            double toward = faceMean(faces, 1, 1, f, 2, f / 2 - 3, 4, f - 4);
            double away = faceMean(faces, 1, 0, f, 2, f / 2 - 3, 4, f - 4);
            // A flat surface: what Fresnel lets in, as irradiance on a face square to the bent ray, on this face.
            double eta = 1 / Caustics.IOR[1];
            double cos = sun[1];
            double root = Math.sqrt(1 - eta * eta * (1 - cos * cos));
            double[] bent = {-eta * sun[0], -eta * sun[1] + (eta * cos - root), -eta * sun[2]};
            double fresnel = 0.02 + 0.98 * Math.pow(1 - cos, 5);
            double open = (1 - fresnel) * sun[1] / -bent[1] * -bent[0];
            System.out.printf("face toward the sun %.4f (open %.4f), away %.4f%n", toward, open, away);
            assertTrue(toward < 1.02 * open && toward > 0.6 * open, "toward the sun: " + toward + " against " + open);
            assertTrue(away < 0.02 * toward, "away from the sun: " + away);
        }
    }

    /**
     * A box floating turned in the water empties the grid under it, where the surface a column finds is the box's
     * underside. The surface the photons are traced through is the water's level everywhere, under the box too, filled
     * in from around it: a column left at the underside, or the floor, would be a cliff the bicubic surface reaches from
     * outside, and the light it bends draws stripes.
     */
    @Test
    void aBoxInTheWaterLeavesTheSurfaceWhole() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = still(context);
             Caustics light = water.caustics(1, 128, 384)) {
            double middle = (N - 1) * CELL / 2;
            double turn = Math.toRadians(20);
            Solid box = new Solid(middle, (Flip3.WALL + DEPTH) * CELL, middle, 0, Math.sin(turn / 2), 0,
                    Math.cos(turn / 2), 9 * CELL, 3 * CELL, 9 * CELL, 0, 0, 0, 0, 0, 0);
            water.solid(box, CELL);
            water.advance(20);
            light.run(0.35, 0.85, 0.4, 1, box, CELL);
            float[] surface = light.surface();
            // The box, dropped into still water at once, stirs it, so the level is not flat; but between neighbouring
            // columns waves of this grid rise a fraction of a node, and a column left at the box's underside (three
            // nodes down) or the floor (fourteen) would be a cliff.
            double lowest = Double.MAX_VALUE;
            double steepest = 0;
            for (int row = WALL + 1; row < N - WALL - 2; row++) {
                for (int col = WALL + 1; col < N - WALL - 2; col++) {
                    double here = surface[row * N + col];
                    lowest = Math.min(lowest, here);
                    steepest = Math.max(steepest, Math.max(Math.abs(surface[row * N + col + 1] - here),
                            Math.abs(surface[(row + 1) * N + col] - here)));
                }
            }
            System.out.printf("surface: lowest %.2f nodes (the box's underside at %.1f), steepest step %.2f%n",
                    lowest, Flip3.WALL + DEPTH - 3, steepest);
            assertTrue(steepest < 1, "a step of " + steepest + " nodes between neighbouring columns");
            assertTrue(lowest > Flip3.WALL + DEPTH - 3, "the surface reaches down to " + lowest + " nodes");
        }
    }

    /**
     * Still water, the sun to one side: the wall the bent light heads for has, under the water, what a flat surface lets
     * through at that angle, less what the water on the way takes; the wall behind it has none.
     */
    @Test
    void stillWaterLightsTheWallItsLightHeadsFor() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        double[] sun = {0.35, 0.85, 0.4};
        double length = Math.sqrt(sun[0] * sun[0] + sun[1] * sun[1] + sun[2] * sun[2]);
        for (int a = 0; a < 3; a++) {
            sun[a] /= length;
        }
        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = still(context);
             Caustics light = water.caustics(1, 128, 768)) {
            light.run(sun[0], sun[1], sun[2], 1, null, CELL);
            float[] walls = light.wallLight();
            int w = Caustics.WALL_MAP;
            // The bent light runs toward −x, so the −x wall (the first) takes it; across it, u runs along z and v up.
            // The water stands DEPTH nodes over the floor, of the wall's N − 2 above it; the rows well under that.
            int under = (int) (w * (DEPTH - 3.0) / (N - 1 - Flip3.WALL));
            double toward = wallMean(walls, 1, 0, w, 2, under, w / 8, w - w / 8);
            double behind = wallMean(walls, 1, 1, w, 2, under, w / 8, w - w / 8);
            double eta = 1 / Caustics.IOR[1];
            double cos = sun[1];
            double root = Math.sqrt(1 - eta * eta * (1 - cos * cos));
            double[] bent = {-eta * sun[0], -eta * sun[1] + (eta * cos - root), -eta * sun[2]};
            double fresnel = 0.02 + 0.98 * Math.pow(1 - cos, 5);
            double open = (1 - fresnel) * sun[1] / -bent[1] * -bent[0];
            System.out.printf("wall toward the light %.4f (open %.4f), behind %.4f%n", toward, open, behind);
            assertTrue(toward < 1.02 * open && toward > 0.6 * open, "the wall toward the light: " + toward);
            assertTrue(behind < 0.02 * toward, "the wall behind: " + behind);
        }
    }

    /** The mean of a channel of wall {@code wall}'s map over texels {@code v ∈ [v0, v1)} up and {@code u ∈ [u0, u1)}. */
    private static double wallMean(float[] walls, int channel, int wall, int w, int v0, int v1, int u0, int u1) {
        double sum = 0;
        int count = 0;
        for (int v = v0; v < v1; v++) {
            for (int u = u0; u < u1; u++) {
                sum += walls[channel * 4 * w * w + wall * w * w + v * w + u];
                count++;
            }
        }
        return sum / count;
    }

    /** The mean of a channel of face {@code face}'s map over texels {@code [u0, u1) × [v0, v1)}. */
    private static double faceMean(float[] faces, int channel, int face, int f, int u0, int u1, int v0, int v1) {
        double sum = 0;
        int count = 0;
        for (int v = v0; v < v1; v++) {
            for (int u = u0; u < u1; u++) {
                sum += faces[channel * 6 * f * f + face * f * f + v * f + u];
                count++;
            }
        }
        return sum / count;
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
