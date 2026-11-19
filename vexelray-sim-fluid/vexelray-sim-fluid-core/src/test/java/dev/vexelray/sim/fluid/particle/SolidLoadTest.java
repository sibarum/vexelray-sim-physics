package dev.vexelray.sim.fluid.particle;

import dev.vexelray.sim.core.coupling.Load;
import dev.vexelray.sim.core.coupling.Solid;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;

/** The fluid's side of the boundary contract, on the host: a solid in node units, and the load its nodes' impulses make. */
class SolidLoadTest {

    private static final int N = 8;

    @Test
    void aSolidIsPackedInNodeUnits() {
        double cell = 0.5;
        Solid s = new Solid(1, 2, 3, 0, 0, 0, 1, 0.5, 0.25, 1, 2, 0, 0, 0, 0, 3);
        int[] words = Flip3.solid(s, cell);
        assertEquals(Flip3.SOLID_WORDS, words.length);
        assertEquals(2f, Float.intBitsToFloat(words[0]), "the centre in nodes");
        assertEquals(1f, Float.intBitsToFloat(words[6]), "the orientation as it is");
        assertEquals(0.5f, Float.intBitsToFloat(words[8]), "a half extent in nodes");
        assertEquals(4f, Float.intBitsToFloat(words[10]), "the velocity in nodes a second");
        assertEquals(3f, Float.intBitsToFloat(words[15]), "the spin as it is");
    }

    @Test
    void anImpulseOffTheCentreIsAForceAndATorque() {
        // One node, one along x from the centre at node (3, 3, 3), gave the solid an impulse of 2 along y in node units.
        float[] gix = new float[N * N * N];
        float[] giy = new float[N * N * N];
        float[] giz = new float[N * N * N];
        giy[(3 * N + 3) * N + 4] = 2;
        double cell = 0.1;
        double density = 1000;
        double seconds = 0.01;
        Solid s = Solid.resting(3 * cell, 3 * cell, 3 * cell, 0.2, 0.2, 0.2);
        Load load = Flip3.solidLoad(gix, giy, giz, N, N, s, cell, density, 1, seconds);
        // A node of rest fluid is 1000 · 0.1³ = 1 kg, a node unit of velocity 0.1 m/s: the impulse is 0.2 N·s.
        assertEquals(0.2 / seconds, load.fy(), 1e-9);
        assertEquals(0, load.fx(), 1e-12);
        // r × J with r = (0.1, 0, 0) m and J = (0, 0.2, 0) N·s: about z, over the interval.
        assertEquals(0.1 * 0.2 / seconds, load.tz(), 1e-9);
        assertEquals(0, load.tx(), 1e-12);
    }
}
