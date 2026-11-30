package dev.vexelray.sim.physics.gui;

import dev.supirvast.vastir.tools.GpuContext;
import dev.vexelray.sim.core.coupling.Solid;
import dev.vexelray.sim.fluid.gui.ParticleSimulation3;
import dev.vexelray.sim.fluid.particle.Flip3;
import dev.vexelray.sim.fluid.particle.Sizes;
import dev.vexelray.sim.physics.Coupling;
import dev.vexelray.sim.rigid.box.BoxStep;
import dev.vexelray.sim.rigid.box.Boxes;
import dev.vexelray.sim.rigid.gui.BoxSimulation;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * Particles of varying size ({@link Sizes}) through a splash: a box dropped into still water. Still water keeps its
 * particles whole; the splash splits them where it stirs the water; once it is calm again they come back together; and
 * no mass is made or lost on the way.
 *
 * <p>A GPU test, on a device of its own, and seconds of simulated time, so {@code -Pphysics}.
 */
@Tag("physics")
class SplashSizesTest {

    private static final int N = 40;
    private static final double CELL = 1.0 / (N - 1);
    private static final double G = 9.81;
    private static final double WATER = 1000;
    private static final int PPC = 8;
    private static final int DEPTH = 14;
    private static final float LARGEST = 1f / PPC;

    /** The box: 30 cm square, 16 cm high, half the water's density, dropped from 35 cm over the surface. */
    private static final double HX = 0.15;
    private static final double HY = 0.08;
    private static final double HZ = 0.15;
    private static final double DENSITY = 0.5 * WATER;
    private static final double DROP = 0.35;

    private static final double EXCHANGE = 0.002;
    private static final double SETTLE_WATER = 0.5;
    private static final double RUN = Double.parseDouble(System.getProperty("splash.seconds", "4"));

    /** Split at, and calm under, in a second's inverse. */
    static final double SPLIT = Double.parseDouble(System.getProperty("sizes.split", "8"));
    static final double CALM = Double.parseDouble(System.getProperty("sizes.calm", "3"));
    /** Thrown clear under, and landed over, these shares of rest; how fast a parcel spreads, and how wide it splits. */
    static final double THIN = Double.parseDouble(System.getProperty("parcels.thin", "0.15"));
    static final double FINE = Double.parseDouble(System.getProperty("parcels.fine", "0.45"));
    static final double LAND = Double.parseDouble(System.getProperty("parcels.land", "0.6"));
    static final double COHESION = Double.parseDouble(System.getProperty("splash.cohesion", "0.1"));
    static final double SPREAD = 0.05;
    static final double WIDEST = 0.5;

    @Test
    void aSplashSplitsTheWaterAndItComesBackTogetherWithNoMassLost() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        int inside = N - 3;
        int seeded = inside * DEPTH * inside * PPC;
        int slots = 2 * seeded;
        float[][] at = new float[3][slots];
        float[] mass = new float[slots];
        Random random = new Random(1);
        int p = 0;
        for (int layer = 0; layer < inside; layer++) {
            for (int row = 0; row < DEPTH; row++) {
                for (int col = 0; col < inside; col++) {
                    for (int s = 0; s < PPC; s++, p++) {
                        at[0][p] = Flip3.WALL + col + octant(s, 0, random);
                        at[1][p] = Flip3.WALL + row + octant(s, 1, random);
                        at[2][p] = Flip3.WALL + layer + octant(s, 2, random);
                        mass[p] = LARGEST;
                    }
                }
            }
        }
        // The empty slots sit in the middle of the box, as no water does, with no mass.
        for (int k = seeded; k < slots; k++) {
            for (int a = 0; a < 3; a++) {
                at[a][k] = (N - 1) / 2f;
            }
        }
        double gNodes = G / CELL;
        double fall = Math.sqrt(2 * gNodes * DEPTH);
        double sound = 5 * fall;
        double bulk = sound * sound;
        double dt = Flip3.stableStep(bulk, 1, 2.5 * fall, 0.3);
        // As the coupled demo's water holds together: a tenth of the pull, so a splash can come apart.
        int[] fluidParams = Flip3.params(dt, 0, -gNodes, 0, bulk, 1, 0, COHESION);

        double width = (N - 1) * CELL;
        double bodyMass = DENSITY * 8 * HX * HY * HZ;
        double surface = (Flip3.WALL + DEPTH) * CELL;
        double centre = width / 2;

        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = new ParticleSimulation3(ParticleSimulation3.prepareWithSolid(context, N, N,
                     N, slots, true));
             BoxSimulation box = new BoxSimulation(context, new BoxStep(1, 1))) {
            water.load(at, new float[3][slots], mass, fluidParams);
            water.sizes(Sizes.withParcels(Sizes.params(LARGEST, LARGEST / 8, SPLIT, CALM, 0.5, 1), CELL,
                    ParticleSimulation3.SIZES_EVERY, THIN, FINE, LAND, SPREAD, WIDEST));
            double total = sum(water.particles("m"));
            CoupledWater fluid = new CoupledWater(water, dt, CELL, WATER, 1);
            fluid.solid(Solid.resting(0, 0, 0, 0, 0, 0));
            fluid.advance((int) Math.round(SETTLE_WATER / dt));
            fluid.load(Solid.resting(0, 0, 0, 0, 0, 0), SETTLE_WATER);
            Census still = census(water);
            System.out.printf("[sizes] split at %.0f/s, calm under %.0f/s; still water: %s%n", SPLIT, CALM, still);

            box.start(new float[] {(float) centre}, new float[] {(float) (surface + HY + DROP)},
                    new float[] {(float) centre}, new float[1], new float[1], new float[1], new float[3][1],
                    new float[][] {{0}, {0}, {0}, {1}}, new float[][] {{(float) HX}, {(float) HY}, {(float) HZ}},
                    new float[] {Boxes.BOX_SHAPE}, new float[] {(float) (1 / bodyMass)},
                    Boxes.params(EXCHANGE, 0, -G, 0, width, width, width));
            Coupling coupling = new Coupling(fluid,
                    new CoupledBoxes(box, h -> Boxes.params(h, 0, -G, 0, width, width, width)), 0, EXCHANGE);
            double interval = coupling.interval();
            int exchanges = (int) Math.round(RUN / interval);
            int every = (int) Math.round(Double.parseDouble(System.getProperty("splash.every", "0.1")) / interval);
            int most = still.active;
            int mostParcels = 0;
            for (int k = 1; k <= exchanges; k++) {
                coupling.advance(1);
                if (k % every == 0) {
                    Census now = census(water);
                    most = Math.max(most, now.active);
                    mostParcels = Math.max(mostParcels, now.parcels);
                    System.out.printf("[sizes] t=%.1f s  %s%n", k * interval, now);
                    assertEquals(total, now.mass, 1e-4 * total, "the water's mass at " + k * interval + " s");
                }
            }
            Census end = census(water);
            System.out.printf("[sizes] most particles at once %d (seeded %d), most parcels %d; at the end %s%n", most,
                    seeded, mostParcels, end);
            assertEquals(0, still.parcels, "still water throws nothing clear");
            assertTrue(mostParcels > 0, "the splash throws some clear");
            assertTrue(end.parcels < mostParcels / 10 + 1, "and nearly all of it has landed by the end: " + end.parcels);
            assertEquals(seeded, still.active, "still water keeps its particles whole");
            assertTrue(most > seeded * 1.02, "the splash splits some of the water: at most " + most);
            assertTrue(end.active < seeded + (most - seeded) / 4,
                    "and most of what it split comes back together: " + end.active + " of at most " + most);
        }
    }

    /** What the particles are at a moment: how many, their mass, how many of each size, and how stirred. */
    private record Census(int active, double mass, int[] sizes, double[] strain, int parcels, double parcelMass,
                          double medianDrop, double highest, int listed) {
        @Override
        public String toString() {
            return String.format("%d particles, mass %.3f; by size 1, 1/2, 1/4, 1/8: %s; |D| 50/90/99/max %.1f %.1f %.1f %.1f;"
                    + " %d parcels, mass %.3f, drops %.2f mm, highest %.1f nodes; %d listed to look", active, mass,
                    Arrays.toString(sizes), strain[0], strain[1], strain[2], strain[3], parcels, parcelMass,
                    medianDrop * 1000, highest, listed);
        }
    }

    private static Census census(ParticleSimulation3 water) {
        float[] m = water.particles("m");
        float[] pm = water.particles("pm");
        float[] drop = water.particles("drop");
        float[] ys = water.particles("y");
        int parcels = 0;
        double parcelMass = 0;
        double highest = 0;
        double[] drops = new double[pm.length];
        for (int q = 0; q < pm.length; q++) {
            if (pm[q] > 0) {
                parcelMass += pm[q];
                highest = Math.max(highest, ys[q]);
                drops[parcels++] = drop[q];
            }
        }
        double[] someDrops = Arrays.copyOf(drops, parcels);
        Arrays.sort(someDrops);
        double medianDrop = parcels > 0 ? someDrops[parcels / 2] : 0;
        float[][] c = new float[9][];
        String[] names = {"c00", "c01", "c02", "c10", "c11", "c12", "c20", "c21", "c22"};
        for (int k = 0; k < 9; k++) {
            c[k] = water.particles(names[k]);
        }
        int active = 0;
        double total = 0;
        int[] sizes = new int[4];
        double[] strains = new double[m.length];
        for (int p = 0; p < m.length; p++) {
            if (m[p] > 0) {
                total += m[p];
                double share = m[p] / LARGEST;
                int size = (int) Math.round(-Math.log(share) / Math.log(2));
                sizes[Math.max(0, Math.min(3, size))]++;
                double sum = 0;
                for (int a = 0; a < 3; a++) {
                    for (int b = 0; b < 3; b++) {
                        double d = 0.5 * (c[a * 3 + b][p] + c[b * 3 + a][p]);
                        sum += d * d;
                    }
                }
                strains[active++] = Math.sqrt(sum);
            }
        }
        double[] sorted = Arrays.copyOf(strains, active);
        Arrays.sort(sorted);
        double[] at = {sorted[active / 2], sorted[(int) (active * 0.9)], sorted[(int) (active * 0.99)],
                sorted[active - 1]};
        // The counts are integers, read back as the floats of their bits; the third is how many looked for a partner.
        int listed = Float.floatToRawIntBits(water.particles("sizeCounts")[2]);
        return new Census(active, total + parcelMass, sizes, at, parcels, parcelMass, medianDrop, highest, listed);
    }

    private static double sum(float[] values) {
        double out = 0;
        for (float v : values) {
            out += v;
        }
        return out;
    }

    private static float octant(int s, int axis, Random random) {
        return (((s >> axis) & 1) + 0.25f + 0.5f * random.nextFloat()) / 2;
    }
}
