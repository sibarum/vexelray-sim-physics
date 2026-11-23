package dev.vexelray.sim.fluid.gui;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The spray's optics against what is known of drops and fog: the bounds physics sets, the closed forms, and the
 * measured extinction of fog. No device: these are the formulas the drawing uses, checked before it uses them.
 */
class SprayOpticsTest {

    @Test
    void aDropStopsBetweenOnceAndTwiceItsCrossSection() {
        for (double r = 1e-6; r <= 5e-3; r *= 1.5) {
            double q = SprayOptics.efficiency(r, SprayOptics.PIXEL);
            assertTrue(q >= 1 && q <= 2, "Q at " + r + " m: " + q);
        }
        // Fog's drops diffract wider than a pixel, so all of it is lost; a splash's into the pixel it was headed for.
        assertTrue(SprayOptics.efficiency(10e-6, SprayOptics.PIXEL) > 1.9, "fog: the extinction paradox's 2");
        assertTrue(SprayOptics.efficiency(SprayOptics.DROP, SprayOptics.PIXEL) < 1.4, "a splash's drops: mostly into the pixel");
        assertTrue(SprayOptics.efficiency(SprayOptics.LARGEST, SprayOptics.PIXEL) < 1.01, "the largest: 1");
    }

    @Test
    void fogsMeasuredExtinctionFallsWhereFogsDropsPutIt() {
        // Kunkel's fit to measured fog, against ours for fog's drops of 5 to 15 µm: inside, over fog's whole range.
        for (double grams : new double[] {0.01, 0.05, 0.1, 0.2, 0.5, 1}) {
            double fraction = grams * 1e-3 / SprayOptics.RHO;
            double fine = SprayOptics.extinction(fraction, 5e-6, SprayOptics.efficiency(5e-6, SprayOptics.PIXEL));
            double coarse = SprayOptics.extinction(fraction, 15e-6, SprayOptics.efficiency(15e-6, SprayOptics.PIXEL));
            double measured = SprayOptics.kunkel(grams);
            System.out.printf("%.2f g/m³: ours %.4f to %.4f a metre, Kunkel's %.4f; you see %.0f m%n", grams, coarse,
                    fine, measured, SprayOptics.KOSCHMIEDER / measured);
            assertTrue(measured > coarse && measured < fine, "Kunkel's " + measured + " in [" + coarse + ", " + fine
                    + "] at " + grams + " g/m³");
        }
    }

    @Test
    void theDropsAreNeverSmallerThanTheEnergyAllowsNorLargerThanHoldTogether() {
        assertTrue(SprayOptics.DROP < SprayOptics.LARGEST, "the default holds together");
        double fraction = 0.01;
        for (double v = 0.5; v <= 10; v += 0.25) {
            double r = SprayOptics.dropRadius(v);
            assertTrue(r >= SprayOptics.smallestDrop(v), "no smaller than the energy allows at " + v + " m/s");
            double q = SprayOptics.efficiency(r, SprayOptics.PIXEL);
            assertTrue(SprayOptics.extinction(fraction, r, q) <= SprayOptics.mostExtinction(fraction, v, q) * (1 + 1e-12),
                    "no denser than the energy allows at " + v + " m/s");
        }
        // The bound, stated: 1% water at 2 m/s through 5 cm.
        double q = 1;
        double most = SprayOptics.mostExtinction(fraction, 2, q);
        double least = SprayOptics.extinction(fraction, SprayOptics.LARGEST, q);
        System.out.printf("1%% water at 2 m/s through 5 cm lets through between %.1f%% and %.0f%%; ours %.0f%%%n",
                100 * Math.exp(-most * 0.05), 100 * Math.exp(-least * 0.05),
                100 * Math.exp(-SprayOptics.extinction(fraction, SprayOptics.dropRadius(2), q) * 0.05));
        assertEquals(6 * 0.072 / (1000 * 4.0), SprayOptics.smallestDrop(2), 1e-12, "6σ/(ρv²) at 2 m/s");
    }

    @Test
    void theDropsScatterNearlyAllTheLightTheyStop() {
        assertTrue(SprayOptics.albedo(SprayOptics.DROP) > 0.999, "a splash's drop");
        assertTrue(SprayOptics.albedo(SprayOptics.LARGEST) > 0.99, "the largest");
        assertTrue(SprayOptics.albedo(SprayOptics.LARGEST) <= 1, "none made");
    }

    @Test
    void theScatteringIsAllAccountedForAndLeansForwardAsSaid() {
        for (double g : new double[] {0, 0.5, SprayOptics.FORWARD, 0.9}) {
            int n = 200_000;
            double total = 0;
            double mean = 0;
            for (int k = 0; k < n; k++) {
                double cos = -1 + 2 * (k + 0.5) / n;
                double p = SprayOptics.phase(g, cos) * 2 * Math.PI * 2.0 / n;
                total += p;
                mean += p * cos;
            }
            assertEquals(1, total, 1e-3, "all of it, at g = " + g);
            assertEquals(g, mean, 1e-3, "its mean cosine, at g = " + g);
        }
    }

    @Test
    void lightThroughASlabIsBeerLambertWhateverItIsCutInto() {
        // The drawing lays a slab down in thin slices, each over what is behind: c·α + under·(1 − α).
        double beta = 30;
        double length = 0.05;
        for (int slices : new int[] {1, 7, 64}) {
            double through = 1;
            for (int k = 0; k < slices; k++) {
                double alpha = 1 - Math.exp(-beta * length / slices);
                through *= 1 - alpha;
            }
            assertEquals(Math.exp(-beta * length), through, 1e-12, slices + " slices");
        }
    }
}
