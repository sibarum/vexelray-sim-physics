package dev.vexelray.sim.fluid.particle;

import dev.supirvast.vastir.pass.Pass;
import dev.supirvast.vastir.tools.Accelerator;
import dev.supirvast.vastir.tools.PassRunner;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;

import java.util.Arrays;
import java.util.List;
import java.util.Random;

import static dev.vexelray.sim.fluid.particle.ScatterTest.bits;

/**
 * What a call of {@link Sizes} costs on the GPU, pass by pass, on the coupled demo's water at rest: 40 nodes a side,
 * eight particles a cell 14 cells deep, and as many slots again empty. Prints, holds nothing. {@code -Dflip.sweep=true}.
 */
class SizesBenchTest {

    private static final int N = 40;
    private static final int DEPTH = 14;
    private static final int PPC = 8;
    private static final int ROUNDS = 50;

    @Test
    @EnabledIfSystemProperty(named = "flip.sweep", matches = "true")
    void whatACallCostsPassByPass() {
        int inside = N - 3;
        int seeded = inside * inside * DEPTH * PPC;
        int slots = 2 * seeded;
        Flip3Step step = new Flip3Step(N, N, N, slots, false, false, true, true, true);
        try (Accelerator accelerator = new Accelerator()) {
            ScatterTest.assumeGpu(accelerator);
            try (PassRunner runner = PassRunner.gpu(accelerator, step, Scatter.WORKGROUP, Scatter.SUBGROUP)) {
                runner.clear();
                Random random = new Random(1);
                float[][] at = new float[3][slots];
                float[] m = new float[slots];
                for (int a = 0; a < 3; a++) {
                    Arrays.fill(at[a], seeded, slots, (N - 1) / 2f);
                }
                int p = 0;
                for (int z = 0; z < inside; z++) {
                    for (int y = 0; y < DEPTH; y++) {
                        for (int x = 0; x < inside; x++) {
                            for (int s = 0; s < PPC; s++, p++) {
                                at[0][p] = Flip3.WALL + x + random.nextFloat();
                                at[1][p] = Flip3.WALL + y + random.nextFloat();
                                at[2][p] = Flip3.WALL + z + random.nextFloat();
                                // After a splash, about one in thirty is left at three quarters, beside whole ones.
                                m[p] = Boolean.getBoolean("sizes.bench.split") && p % 30 == 0 ? 0.75f / PPC : 1f / PPC;
                            }
                        }
                    }
                }
                runner.write("x", bits(at[0]));
                runner.write("y", bits(at[1]));
                runner.write("z", bits(at[2]));
                runner.write("m", bits(m));
                float[] ones = new float[slots];
                Arrays.fill(ones, 1);
                runner.write("j", bits(ones));
                float[] rest = new float[N * N * N];
                Arrays.fill(rest, 1);
                runner.write("gm", bits(rest));
                runner.write("params", Flip3.params(1e-3, 0, -380, 0, 100, 1));
                runner.write("sizeParams", Sizes.withParcels(Sizes.params(1.0 / PPC, 1.0 / (8 * PPC), 8, 3, 0.5, 1),
                        1.0 / (N - 1), 16, 0.15, 0.45, 0.6, 0.05, 0.5));
                runner.prepare(step.sizes());
                for (int k = 0; k < 5; k++) {
                    runner.run(step.sizes()).await();
                }
                long start = System.nanoTime();
                for (int k = 0; k < ROUNDS; k++) {
                    runner.run(step.sizes());
                }
                runner.finish();
                System.out.printf("[sizes bench] a whole call, as one submission: %.3f ms%n",
                        (System.nanoTime() - start) / 1e6 / ROUNDS);
                // And each call alone, waited for, as a call between a demo's steps runs: its passes' latency, not their
                // throughput.
                long alone = 0;
                for (int k = 0; k < ROUNDS; k++) {
                    long from = System.nanoTime();
                    runner.run(step.sizes()).await();
                    alone += System.nanoTime() - from;
                }
                long oneStep = 0;
                List<Pass> clearOnly = step.sizes().subList(0, 1);
                for (int k = 0; k < ROUNDS; k++) {
                    long from = System.nanoTime();
                    runner.run(clearOnly).await();
                    oneStep += System.nanoTime() - from;
                }
                System.out.printf("[sizes bench] a call alone, waited for: %.3f ms; one pass alone: %.3f ms%n",
                        alone / 1e6 / ROUNDS, oneStep / 1e6 / ROUNDS);
                int[] counts = runner.read("sizeCounts");
                int parts = 0;
                int active = 0;
                for (int word : runner.read("m")) {
                    float mass = Float.intBitsToFloat(word);
                    active += mass > 0 ? 1 : 0;
                    parts += mass > 0 && mass < (1 - 1e-3f) / PPC ? 1 : 0;
                }
                System.out.printf("[sizes bench] after the calls: %d particles, %d not whole; %d free, %d listed to look%n",
                        active, parts, counts[0], counts[2]);
                // Each pass alone, after a whole call: the list only ever made just after it is cleared, or a slot put
                // on its cell's list twice would make a loop of it.
                List<Pass> passes = step.sizes();
                for (int which = 0; which < passes.size(); which++) {
                    if (passes.get(which).name().equals("sizeClear")) {
                        continue;
                    }
                    List<Pass> one = passes.get(which).name().equals("sizeList") ? passes.subList(0, 2) : List.of(passes.get(which));
                    runner.prepare(one);
                    runner.run(step.sizes()).await();
                    long from = System.nanoTime();
                    for (int k = 0; k < ROUNDS; k++) {
                        runner.run(one);
                    }
                    runner.finish();
                    System.out.printf("[sizes bench] %-12s %.3f ms%n", passes.get(which).name(),
                            (System.nanoTime() - from) / 1e6 / ROUNDS);
                }
            }
        }
    }
}
