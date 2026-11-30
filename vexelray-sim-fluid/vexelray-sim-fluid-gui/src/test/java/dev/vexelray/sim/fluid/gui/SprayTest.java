package dev.vexelray.sim.fluid.gui;

import dev.supirvast.vastir.tools.GpuContext;
import dev.vexelray.sim.fluid.particle.Flip3;
import org.junit.jupiter.api.Test;

import java.util.HashMap;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * The thrown water as it is kept for the picture ({@link Spray}): every parcel flying, where it is, how spread, its drops'
 * radius and how many, and its slot; nothing else; no more than there is room for. And the technique's stages lower.
 */
class SprayTest {

    private static final int N = 24;
    private static final int SLOTS = 64;
    private static final double CELL = 1.0 / (N - 1);
    private static final int BUBBLES = 16;

    /** Three parcels, in slots 5, 20 and 41: where, mass, drop radius in metres, spread in nodes. */
    private static final int[] PARCELS = {5, 20, 41};
    private static final float[][] AT = {{6, 15, 7}, {12, 18, 12}, {17, 9, 4.5f}};
    private static final float[] MASS = {0.125f, 0.0625f, 0.01f};
    private static final float[] DROP = {0.0045f, 0.0005f, 0.001f};
    private static final float[] SPREAD = {0.3f, 0.6f, 1.2f};

    @Test
    void everyParcelFlyingIsKeptWithItsDrops() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = water(context);
             Caustics light = water.caustics(1, 64, 128, BUBBLES, 8)) {
            light.run(0, 1, 0, 1, null, CELL, 0);
            float[] shown = light.shownSpray();
            Map<Integer, Integer> entries = new HashMap<>();
            for (int e = 0; e < light.spray(); e++) {
                if (shown[e * Spray.SHOWN + Spray.DROP] > 0) {
                    entries.put(Math.round(shown[e * Spray.SHOWN + Spray.SLOT]), e);
                }
            }
            assertEquals(PARCELS.length, entries.size(), "one entry a parcel, none for water or an empty slot");
            for (int k = 0; k < PARCELS.length; k++) {
                int base = entries.get(PARCELS[k]) * Spray.SHOWN;
                for (int a = 0; a < 3; a++) {
                    assertEquals(AT[k][a], shown[base + a], 1e-6, "parcel " + k + " along " + a);
                }
                assertEquals(SPREAD[k], shown[base + Spray.SPREAD], 1e-6, "its spread");
                assertEquals(DROP[k], shown[base + Spray.DROP], 1e-9, "its drops' radius");
                double drops = Spray.drops(MASS[k], DROP[k], 1, CELL);
                assertEquals(drops, shown[base + Spray.DROPS], 1e-4 * drops, "how many drops it holds");
            }
            // Rain's largest, 4.5 mm, from an eighth of a node's water at 4.3 cm a node: a few dozen; a mist's, thousands.
            assertTrue(Spray.drops(MASS[0], DROP[0], 1, CELL) < 50, "coarse drops are few");
            assertTrue(Spray.drops(MASS[1], DROP[1], 1, CELL) > 1000, "fine drops are many");
        }
    }

    @Test
    void noMoreAreKeptThanThereIsRoomFor() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = water(context);
             Caustics light = water.caustics(1, 64, 128, BUBBLES, 2)) {
            light.run(0, 1, 0, 1, null, CELL, 0);
            float[] shown = light.shownSpray();
            assertEquals(2 * Spray.SHOWN, shown.length);
            for (int e = 0; e < 2; e++) {
                assertTrue(shown[e * Spray.SHOWN + Spray.DROP] > 0, "entry " + e + " is filled");
            }
        }
    }

    @Test
    void onlyWaterThatSplitsThrowsSpray() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = new ParticleSimulation3(ParticleSimulation3.prepareWithSolid(context, N, N, N,
                     SLOTS))) {
            assertThrows(IllegalStateException.class, () -> water.caustics(1, 64, 128, BUBBLES, 8));
        }
    }

    @Test
    void theTechniquesStagesLower() {
        SurfaceTechnique.Grid grid = new SurfaceTechnique.Grid(N, N, N, 1, Caustics.MAP, Bubbles.CAP, Spray.CAP);
        SprayTechnique spray = new SprayTechnique(grid, null, 1.2, 0.05, 60, new double[] {0, 1, 0});
        assertTrue(spray.vertexSpirv().length > 0, "vertex stage");
        assertTrue(spray.fragmentSpirv().length > 0, "fragment stage");
        assertEquals(Caustics.words(N, N, N, Caustics.MAP) + Bubbles.words(Bubbles.CAP, N * N)
                + Spray.words(Spray.CAP), grid.words(), "the spray kept after the bubbles");
    }

    /** A few particles of water at rest in the middle, three parcels flying, and the rest of the slots empty. */
    private static ParticleSimulation3 water(GpuContext context) {
        ParticleSimulation3 water = new ParticleSimulation3(ParticleSimulation3.prepareWithSolid(context, N, N, N,
                SLOTS, true));
        float[][] at = new float[3][SLOTS];
        float[] mass = new float[SLOTS];
        for (int p = 0; p < SLOTS; p++) {
            for (int a = 0; a < 3; a++) {
                at[a][p] = N / 2f;
            }
        }
        for (int p = 0; p < 8; p++) {
            mass[p == 5 ? 60 : p] = 0.125f;                        // water, never in a parcel's slot
        }
        water.load(at, new float[3][SLOTS], mass, Flip3.params(1e-3, 0, -10, 0, 100, 1, 0, 0.1));
        float[] pm = new float[SLOTS];
        float[] drop = new float[SLOTS];
        float[] spread = new float[SLOTS];
        for (int k = 0; k < PARCELS.length; k++) {
            int p = PARCELS[k];
            for (int a = 0; a < 3; a++) {
                at[a][p] = AT[k][a];
            }
            pm[p] = MASS[k];
            drop[p] = DROP[k];
            spread[p] = SPREAD[k];
        }
        water.poke("x", at[0]);
        water.poke("y", at[1]);
        water.poke("z", at[2]);
        water.poke("pm", pm);
        water.poke("drop", drop);
        water.poke("spread", spread);
        return water;
    }
}
