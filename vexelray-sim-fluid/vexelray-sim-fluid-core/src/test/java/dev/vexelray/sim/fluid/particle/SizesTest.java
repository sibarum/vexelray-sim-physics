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

    /** Calm particles that touch and do not fit together even out, and stay as many as they were. */
    @ParameterizedTest
    @EnumSource(Backend.class)
    void touchingParticlesTooBigToMergeEvenOut(Backend backend) {
        Flip3Step step = step();
        try (Rig rig = Rig.on(backend, step)) {
            seed(rig, 8, M, 0, 13);
            // Every other particle 0.7 of the largest, the rest 0.4 of it more: none fit together, every pair differs.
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
            kept(start, end, "evened out");
            assertEquals(SEEDED, end.active, "evening out neither makes nor empties a particle");
            System.out.printf("%s: from 0.70 and 1.00 of the largest to %.3f to %.3f%n", backend, end.least / M,
                    end.most / M);
            assertTrue(end.most - end.least < 0.1 * M, "within a tenth: " + end.least / M + " to " + end.most / M);
        }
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
