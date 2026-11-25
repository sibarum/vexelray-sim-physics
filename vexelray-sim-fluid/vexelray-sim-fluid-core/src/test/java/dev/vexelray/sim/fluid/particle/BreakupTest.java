package dev.vexelray.sim.fluid.particle;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** The drops thrown water breaks into, against the bounds energy and air set on them. */
class BreakupTest {

    @Test
    void theDropsAreNeverSmallerThanTheEnergyAllowsNorLargerThanHoldTogether() {
        assertTrue(Breakup.DROP < Breakup.LARGEST, "the default holds together");
        for (double v = 0.05; v <= 10; v += 0.05) {
            double r = Breakup.dropRadius(v);
            assertTrue(r <= Breakup.LARGEST, "no larger than holds together at " + v + " m/s");
            assertTrue(r >= Math.min(Breakup.smallestDrop(v), Breakup.LARGEST),
                    "no smaller than the energy allows at " + v + " m/s");
        }
        assertEquals(6 * 0.072 / (1000 * 4.0), Breakup.smallestDrop(2), 1e-12, "6σ/(ρv²) at 2 m/s");
        assertEquals(Breakup.DROP, Breakup.dropRadius(5), 0, "fast water breaks to a splash's drops");
        assertEquals(Breakup.LARGEST, Breakup.dropRadius(0.1), 0, "slow water is held to rain's largest");
    }
}
