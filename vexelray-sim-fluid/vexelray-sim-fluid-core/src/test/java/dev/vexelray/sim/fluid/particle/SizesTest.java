package dev.vexelray.sim.fluid.particle;

import dev.vexelray.sim.fluid.particle.ScatterTest.Backend;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.Arrays;
import java.util.Random;

import static dev.vexelray.sim.fluid.particle.ScatterTest.bits;
import static dev.vexelray.sim.fluid.particle.ScatterTest.floats;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Particles of varying size ({@link Sizes}): stirred water splits into free slots, calm water that touches evens out and
 * merges, water between does neither, and mass, momentum, the centre of mass and {@code Σ m·J} are kept through all of it.
 */
class SizesTest {

    private static final int N = 12;
    /** A block of cells, eight particles a cell as the demos seed them, and as many slots again empty. */
    private static final int FROM = 4;
    private static final int CELLS = 4;
    private static final int SEEDED = CELLS * CELLS * CELLS * 8;
    private static final int SLOTS = 2 * SEEDED;
    private static final double RHO0 = 1;
    private static final float M = (float) (RHO0 / 8);
    /** Split at, and calm under, in a second's inverse. */
    private static final double SPLIT = 20;
    private static final double CALM = 5;

    private static final String[] AFFINE = {"c00", "c01", "c02", "c10", "c11", "c12", "c20", "c21", "c22"};

    private record Totals(int active, double mass, double[] momentum, double[] centre, double volume, double least,
                          double most) {
    }

    private static Flip3Step step() {
        return new Flip3Step(N, N, N, SLOTS, false, false, false, false, true);
    }

    /**
     * The block seeded with particles of {@code mass}, {@code perCell} a cell jittered about a lattice, their {@code C}
     * a pure strain of {@code strain} (its size {@code |D|}) plus a turn that does not count, and random velocities.
     */
    private static void seed(Rig rig, int perCell, float mass, double strain, long seed) {
        Random random = new Random(seed);
        float[][] at = new float[3][SLOTS];
        float[][] velocity = new float[3][SLOTS];
        float[][] affine = new float[9][SLOTS];
        float[] m = new float[SLOTS];
        float[] j = new float[SLOTS];
        Arrays.fill(j, 1);
        int side = (int) Math.round(Math.cbrt(perCell));
        int k = 0;
        for (int cz = 0; cz < CELLS; cz++) {
            for (int cy = 0; cy < CELLS; cy++) {
                for (int cx = 0; cx < CELLS; cx++) {
                    for (int s = 0; s < perCell; s++) {
                        int[] cell = {cx, cy, cz};
                        int[] sub = {s % side, (s / side) % side, s / (side * side)};
                        for (int a = 0; a < 3; a++) {
                            at[a][k] = FROM + cell[a] + (sub[a] + 0.5f + 0.1f * (random.nextFloat() - 0.5f)) / side;
                            velocity[a][k] = 2 * random.nextFloat() - 1;
                        }
                        // A shear of strain |D| (c01 = c10 = s/√2 has |D| = s), and a turn about z (c01 − c10) on top.
                        float shear = (float) (strain / Math.sqrt(2));
                        float turn = 30 * random.nextFloat();
                        affine[1][k] = shear + turn;
                        affine[3][k] = shear - turn;
                        m[k] = mass;
                        j[k] = 0.9f + 0.2f * random.nextFloat();
                        k++;
                    }
                }
            }
        }
        String[] axes = {"x", "y", "z"};
        String[] speeds = {"u", "v", "w"};
        for (int a = 0; a < 3; a++) {
            rig.write(axes[a], bits(at[a]));
            rig.write(speeds[a], bits(velocity[a]));
        }
        for (int c = 0; c < 9; c++) {
            rig.write(AFFINE[c], bits(affine[c]));
        }
        rig.write("m", bits(m));
        rig.write("j", bits(j));
        rig.write("sizeParams", Sizes.params(M, M / 8, SPLIT, CALM, 0.5, RHO0));
    }

    /** Every slot's {@code C} set to a pure strain of {@code strain}: the water stirred, or calmed. */
    private static void stir(Rig rig, double strain) {
        float[] shear = new float[SLOTS];
        Arrays.fill(shear, (float) (strain / Math.sqrt(2)));
        float[] none = new float[SLOTS];
        for (int c = 0; c < 9; c++) {
            rig.write(AFFINE[c], bits(c == 1 || c == 3 ? shear : none));
        }
    }

    private static Totals totals(Rig rig) {
        float[] m = floats(rig.read("m"));
        float[] j = floats(rig.read("j"));
        float[][] at = {floats(rig.read("x")), floats(rig.read("y")), floats(rig.read("z"))};
        float[][] vel = {floats(rig.read("u")), floats(rig.read("v")), floats(rig.read("w"))};
        int active = 0;
        double mass = 0;
        double volume = 0;
        double least = Double.MAX_VALUE;
        double most = 0;
        double[] momentum = new double[3];
        double[] centre = new double[3];
        for (int k = 0; k < SLOTS; k++) {
            if (m[k] > 0) {
                active++;
                mass += m[k];
                volume += m[k] * j[k];
                least = Math.min(least, m[k]);
                most = Math.max(most, m[k]);
                for (int a = 0; a < 3; a++) {
                    momentum[a] += m[k] * vel[a][k];
                    centre[a] += m[k] * at[a][k];
                }
            }
        }
        for (int a = 0; a < 3; a++) {
            centre[a] /= mass;
        }
        return new Totals(active, mass, momentum, centre, volume, least, most);
    }

    private static void kept(Totals before, Totals after, String when) {
        assertEquals(before.mass, after.mass, 1e-5 * before.mass, when + ": mass");
        assertEquals(before.volume, after.volume, 1e-4 * before.volume, when + ": Σ m·J");
        for (int a = 0; a < 3; a++) {
            assertEquals(before.momentum[a], after.momentum[a], 1e-3, when + ": momentum " + a);
            assertEquals(before.centre[a], after.centre[a], 1e-4, when + ": centre of mass " + a);
        }
    }

    /** Stirred water halves once a call into the free slots, down to the smallest, keeping what it adds up to. */
    @ParameterizedTest
    @EnumSource(Backend.class)
    void stirredWaterSplitsIntoTheFreeSlotsAndKeepsItsSums(Backend backend) {
        Flip3Step step = step();
        try (Rig rig = Rig.on(backend, step)) {
            seed(rig, 8, M, 2 * SPLIT, 3);
            Totals start = totals(rig);
            assertEquals(SEEDED, start.active);
            rig.run(step.sizes());
            Totals once = totals(rig);
            assertEquals(SLOTS, once.active, "every particle took a free slot");
            assertEquals(M / 2, once.most, 1e-7, "and is half what it was");
            assertEquals(M / 2, once.least, 1e-7, "every one");
            kept(start, once, "split once");
            // No free slot is left, so another call splits nothing.
            rig.run(step.sizes());
            Totals full = totals(rig);
            assertEquals(SLOTS, full.active, "nothing to split into");
            kept(start, full, "with no free slot");
        }
    }

    /** No particle is split smaller than the smallest, however stirred. */
    @ParameterizedTest
    @EnumSource(Backend.class)
    void noSplitGoesBelowTheSmallest(Backend backend) {
        Flip3Step step = step();
        try (Rig rig = Rig.on(backend, step)) {
            seed(rig, 1, M / 4, 2 * SPLIT, 5);
            rig.write("sizeParams", Sizes.params(M, M / 8, SPLIT, CALM, 0.5, RHO0));
            Totals start = totals(rig);
            rig.run(step.sizes());
            assertEquals(2 * start.active, totals(rig).active, "a quarter halves to the smallest");
            rig.run(step.sizes());
            Totals after = totals(rig);
            assertEquals(2 * start.active, after.active, "and the smallest does not halve again");
            assertEquals(M / 8, after.least, 1e-7);
            kept(start, after, "at the smallest");
        }
    }

    /** Split water, calmed, comes back together to the largest: as many particles as it was seeded with. */
    @ParameterizedTest
    @EnumSource(Backend.class)
    void calmWaterComesBackTogetherToTheLargest(Backend backend) {
        Flip3Step step = step();
        try (Rig rig = Rig.on(backend, step)) {
            seed(rig, 8, M, 2 * SPLIT, 11);
            Totals start = totals(rig);
            rig.run(step.sizes());
            assertEquals(SLOTS, totals(rig).active);
            stir(rig, 0);
            int calls = 0;
            Totals now = totals(rig);
            while (now.active > SEEDED * 1.05 && calls < 40) {
                rig.run(step.sizes());
                calls++;
                now = totals(rig);
                kept(start, now, "call " + calls);
                assertTrue(now.most <= M * (1 + 2 * Sizes.SAME), "none larger than the largest: " + now.most);
            }
            System.out.printf("%s: %d particles back to %d in %d calls (seeded %d); sizes %.3f to %.3f of the largest%n",
                    backend, SLOTS, now.active, calls, SEEDED, now.least / M, now.most / M);
            assertTrue(now.active <= SEEDED * 1.05, now.active + " particles after " + calls + " calls");
        }
    }

    /**
     * Calm particles that touch and do not fit together make one of the two whole, and what is left over merges in its
     * turn: water of particles too big to pair comes back to whole particles, all but a few, and fewer of them.
     */
    @ParameterizedTest
    @EnumSource(Backend.class)
    void touchingParticlesTooBigToMergeComeBackWhole(Backend backend) {
        Flip3Step step = step();
        try (Rig rig = Rig.on(backend, step)) {
            seed(rig, 8, M, 0, 13);
            // Every other particle 0.7 of the largest, the rest whole: no two of the 0.7 fit together.
            float[] m = floats(rig.read("m"));
            for (int k = 0; k < SEEDED; k++) {
                m[k] = k % 2 == 0 ? 0.7f * M : M;
            }
            rig.write("m", bits(m));
            Totals start = totals(rig);
            for (int call = 0; call < 20; call++) {
                rig.run(step.sizes());
            }
            Totals end = totals(rig);
            kept(start, end, "made whole");
            int parts = 0;
            for (float mass : floats(rig.read("m"))) {
                parts += mass > 0 && mass < (1 - 1e-3) * M ? 1 : 0;
            }
            // 256 whole and 256 of 0.7 are 435.2 of the largest: 435 whole and a fifth, at best.
            int fewest = (int) Math.ceil(start.mass / M - 1e-6);
            System.out.printf("%s: 0.70 and 1.00 of the largest, %d particles, come to %d (%d whole at best), %d not"
                    + " whole, from %.3f to %.3f%n", backend, start.active, end.active, fewest, parts, end.least / M,
                    end.most / M);
            // Evening out left all 512 part-sized. What stays is a piece more than a node from any other in water that
            // never moves, as this does not: 29 of 512, and 447 particles.
            assertTrue(parts <= SEEDED / 16, "all but a few whole: " + parts + " are not");
            assertTrue(end.active <= fewest + SEEDED / 32, "and fewer: " + end.active + ", at best " + fewest);
        }
    }

    // --- parcels ------------------------------------------------------------------------------------------------

    private static final double CELL = 0.025;
    private static final double DT = 0.001;
    private static final int EVERY = 16;
    private static final double G = 9.81 / CELL;
    /** The pool the parcels land in: rest density in every node up to this height, nothing over it. */
    private static final int POOL = 4;

    /** A rig of empty slots over a pool on the grid, with gravity, and parcels on. */
    private static void pool(Rig rig) {
        float[] gm = new float[N * N * N];
        for (int k = 0; k < N; k++) {
            for (int j = 0; j <= POOL; j++) {
                for (int i = 0; i < N; i++) {
                    gm[(k * N + j) * N + i] = (float) RHO0;
                }
            }
        }
        rig.write("gm", bits(gm));
        rig.write("params", Flip3.params(DT, 0, -G, 0, 100, RHO0));
        rig.write("sizeParams", Sizes.withParcels(Sizes.params(M, M / 8, SPLIT, CALM, 0.5, RHO0), CELL, EVERY, 0.15,
                0.4, 0.05, 0.5));
        float[] ones = new float[SLOTS];
        Arrays.fill(ones, 1);
        rig.write("j", bits(ones));
    }

    /** One slot's fields set: position, velocity, water mass, and parcel mass, drop radius and spread. */
    private static void put(Rig rig, int slot, float[] at, float[] velocity, float m, float pm, float drop,
                            float spread) {
        String[][] named = {{"x", "y", "z"}, {"u", "v", "w"}};
        for (int a = 0; a < 3; a++) {
            set(rig, named[0][a], slot, at[a]);
            set(rig, named[1][a], slot, velocity[a]);
        }
        set(rig, "m", slot, m);
        set(rig, "pm", slot, pm);
        set(rig, "drop", slot, drop);
        set(rig, "spread", slot, spread);
    }

    private static void set(Rig rig, String field, int slot, float value) {
        float[] all = floats(rig.read(field));
        all[slot] = value;
        rig.write(field, bits(all));
    }

    private static float get(Rig rig, String field, int slot) {
        return floats(rig.read(field))[slot];
    }

    /**
     * Water alone in the air is thrown clear: a parcel of its mass, its drops a splash's. It falls, slower than it would
     * in a vacuum, and lands in the pool as water again, with all its mass.
     */
    @ParameterizedTest
    @EnumSource(Backend.class)
    void waterThrownClearFliesAsAParcelAndLandsAsWater(Backend backend) {
        Flip3Step step = step();
        try (Rig rig = Rig.on(backend, step)) {
            pool(rig);
            float startY = 8;
            put(rig, 0, new float[] {6, startY, 6}, new float[] {0, 0, 0}, M, 0, 0, 0);
            rig.run(step.sizes());
            assertEquals(0, get(rig, "m", 0), 0, "thrown clear, its water is a parcel's");
            assertEquals(M, get(rig, "pm", 0), 0, "with all its mass");
            assertEquals(Breakup.LARGEST, get(rig, "drop", 0), 1e-9, "at rest, it breaks no finer than rain's drops");
            int calls = 0;
            double vacuum = 0;
            while (sum(rig, "pm") > 0 && calls < 200) {
                float before = get(rig, "v", 0);
                rig.run(step.sizes());
                calls++;
                vacuum = before - G * DT * EVERY;
                if (get(rig, "pm", 0) > 0) {
                    assertTrue(get(rig, "v", 0) > vacuum, "the air holds it back: " + get(rig, "v", 0) + " against "
                            + vacuum + " in a vacuum");
                }
            }
            System.out.printf("%s: a parcel fell %.1f nodes in %d calls and landed at %.2f, %.2f nodes a second%n",
                    backend, startY - get(rig, "y", 0), calls, get(rig, "y", 0), get(rig, "v", 0));
            // It may have spread wide enough on the way down to split, and lands as more than one.
            assertEquals(0, sum(rig, "pm"), 0, "it landed");
            assertEquals(M, sum(rig, "m"), 1e-7, "as water, all of it");
            assertTrue(get(rig, "y", 0) < POOL + 1 && get(rig, "y", 0) > POOL - 1, "in the pool's surface: "
                    + get(rig, "y", 0));
        }
    }

    private static double sum(Rig rig, String field) {
        double out = 0;
        for (float value : floats(rig.read(field))) {
            out += value;
        }
        return out;
    }

    /** Fine drops slow in air far faster than coarse ones: a tenth of a millimetre's Stokes time is about 0.12 s. */
    @ParameterizedTest
    @EnumSource(Backend.class)
    void fineDropsSlowFasterThanCoarse(Backend backend) {
        Flip3Step step = step();
        try (Rig rig = Rig.on(backend, step)) {
            pool(rig);
            float speed = 200;
            put(rig, 0, new float[] {3, 9, 4}, new float[] {speed, 0, 0}, 0, M, 0.1e-3f, 0.1f);
            put(rig, 1, new float[] {3, 9, 8}, new float[] {speed, 0, 0}, 0, M, 2e-3f, 0.1f);
            rig.run(step.sizes());
            float fine = get(rig, "u", 0);
            float coarse = get(rig, "u", 1);
            System.out.printf("%s: after %.0f ms at 5 m/s, 0.1 mm drops at %.2f m/s, 2 mm at %.2f m/s%n", backend,
                    1000 * DT * EVERY, fine * CELL, coarse * CELL);
            assertTrue(fine < 0.75 * speed, "a tenth of a millimetre loses a quarter or more: " + fine);
            assertTrue(coarse > 0.98 * speed, "two millimetres keep nearly all of their speed: " + coarse);
        }
    }

    /** A parcel spread wider than the widest splits in two, each half its mass and half its spread, keeping its momentum. */
    @ParameterizedTest
    @EnumSource(Backend.class)
    void aWideParcelSplitsInTwoKeepingItsMomentum(Backend backend) {
        Flip3Step step = step();
        try (Rig rig = Rig.on(backend, step)) {
            pool(rig);
            put(rig, 0, new float[] {6, 9, 6}, new float[] {40, 20, -10}, 0, M, 1e-3f, 0.8f);
            Totals before = parcels(rig);
            // The split happens before the flight; a flight of a nanosecond, so the drag takes none of its momentum.
            rig.write("params", Flip3.params(1e-9, 0, 0, 0, 100, RHO0));
            rig.write("sizeParams", Sizes.withParcels(Sizes.params(M, M / 8, SPLIT, CALM, 0.5, RHO0), CELL, 1, 0.15,
                    0.4, 0.05, 0.5));
            rig.run(step.sizes());
            Totals after = parcels(rig);
            assertEquals(2, after.active, "two parcels");
            assertEquals(before.mass, after.mass, 1e-7, "of the one's mass");
            for (int a = 0; a < 3; a++) {
                assertEquals(before.momentum[a], after.momentum[a], 1e-4, "and its momentum " + a);
            }
            float[] spread = floats(rig.read("spread"));
            float[] pm = floats(rig.read("pm"));
            for (int k = 0; k < SLOTS; k++) {
                if (pm[k] > 0) {
                    assertEquals(M / 2, pm[k], 1e-8, "each half the mass");
                    assertEquals(0.4f, spread[k], 1e-5, "and half the spread");
                }
            }
        }
    }

    /** The parcels' totals, as {@link #totals} has the water's. */
    private static Totals parcels(Rig rig) {
        float[] pm = floats(rig.read("pm"));
        float[][] vel = {floats(rig.read("u")), floats(rig.read("v")), floats(rig.read("w"))};
        int active = 0;
        double mass = 0;
        double[] momentum = new double[3];
        for (int k = 0; k < SLOTS; k++) {
            if (pm[k] > 0) {
                active++;
                mass += pm[k];
                for (int a = 0; a < 3; a++) {
                    momentum[a] += pm[k] * vel[a][k];
                }
            }
        }
        return new Totals(active, mass, momentum, new double[3], 0, 0, 0);
    }

    /** Water stirred between calm and splitting neither splits nor joins; nor does stirred water join. */
    @ParameterizedTest
    @EnumSource(Backend.class)
    void waterBetweenCalmAndStirredIsLeftAlone(Backend backend) {
        Flip3Step step = step();
        try (Rig rig = Rig.on(backend, step)) {
            seed(rig, 8, M / 2, (SPLIT + CALM) / 2, 17);
            Totals start = totals(rig);
            rig.run(step.sizes());
            Totals after = totals(rig);
            assertEquals(start.active, after.active, "half-size particles between calm and stirred stay as they are");
            assertEquals(M / 2, after.most, 1e-7);
            kept(start, after, "left alone");
        }
    }
}
