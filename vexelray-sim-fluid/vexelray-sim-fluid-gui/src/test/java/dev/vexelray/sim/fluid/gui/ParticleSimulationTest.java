package dev.vexelray.sim.fluid.gui;

import dev.supirvast.vastir.tools.GpuContext;
import dev.vexelray.sim.fluid.particle.Flip;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * The 2D simulation on an application's device, as the demo's physics lane runs it on the queue it is lent: it steps
 * the same water as one on a device of its own, and closing it leaves the context open for the next.
 */
class ParticleSimulationTest {

    private static final int N = 48;
    private static final int WIDTH = 12;
    private static final int HEIGHT = 20;
    private static final double G = 9.81 * (N - 1);
    private static final int STEPS = 60;

    @Test
    void onAnApplicationsDeviceItStepsTheSameWater() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        float[][] column = column(new Random(5));
        double[] alone;
        try (ParticleSimulation sim = new ParticleSimulation(N, N, column[0].length)) {
            alone = run(sim, column);
        }
        try (GpuContext context = GpuContext.open()) {
            for (int round = 0; round < 2; round++) {   // the second on a context the first was closed on
                try (ParticleSimulation sim = new ParticleSimulation(context, N, N, column[0].length, false, false,
                        false, false, false)) {
                    assertTrue(sim.onGpu(), "a simulation on a context runs on its device");
                    double[] shared = run(sim, column);
                    assertEquals(alone[0], shared[0], 1e-3 * alone[0], "grid mass, round " + round);
                    assertEquals(alone[1], shared[1], 0.05, "the water's centre in x, round " + round);
                    assertEquals(alone[2], shared[2], 0.05, "the water's centre in y, round " + round);
                }
            }
        }
    }

    /** Steps a dam break and gives the grid's mass and the particles' mean position. */
    private static double[] run(ParticleSimulation sim, float[][] column) {
        int count = column[0].length;
        double fall = Math.sqrt(2 * G * HEIGHT);
        double bulk = 25 * fall * fall;
        double dt = Flip.stableStep(bulk, 1, fall, 0.3);
        sim.load(column[0], column[1], new float[count], new float[count], column[2], Flip.params(dt, 0, -G, bulk, 1));
        sim.advance(STEPS, 10);
        double mass = 0;
        for (float m : sim.grid()[0]) {
            mass += m;
        }
        float[][] at = sim.positions();
        double x = 0;
        double y = 0;
        for (int p = 0; p < count; p++) {
            assertTrue(Float.isFinite(at[0][p]) && Float.isFinite(at[1][p]), "particle " + p + " is not finite");
            x += at[0][p];
            y += at[1][p];
        }
        return new double[] {mass, x / count, y / count};
    }

    /** A column of water against the left wall, four particles a cell, jittered. */
    private static float[][] column(Random random) {
        int count = WIDTH * HEIGHT * 4;
        float[][] c = new float[3][count];
        int p = 0;
        for (int i = 0; i < WIDTH; i++) {
            for (int j = 0; j < HEIGHT; j++) {
                for (int k = 0; k < 4; k++) {
                    c[0][p] = (float) (Flip.WALL + i + random.nextDouble());
                    c[1][p] = (float) (Flip.WALL + j + random.nextDouble());
                    c[2][p] = 0.25f;
                    p++;
                }
            }
        }
        return c;
    }
}
