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

import java.util.Random;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * What a coupled exchange costs against the water's steps alone: the demo's water (40 nodes, four particles a cell,
 * sizes) and box, timed as the coupling runs them, and the same steps run with no exchange between. The difference is
 * what the exchange's waits and the box's step add. Only measures, so only with {@code -Dexchange.cost=true}.
 */
@Tag("physics")
class ExchangeCostTest {

    private static final int N = 40;
    private static final double CELL = 1.0 / (N - 1);
    private static final double G = 9.81;
    private static final int PPC = 4;
    private static final int DEPTH = (int) Math.round(14.0 / 39 * (N - 1));
    private static final double EXCHANGE = 0.002;

    @Test
    void anExchangeAgainstTheWaterAlone() {
        assumeTrue(Boolean.getBoolean("exchange.cost"), "only measures: -Dexchange.cost=true");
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
                        at[0][p] = Flip3.WALL + col + random.nextFloat();
                        at[1][p] = Flip3.WALL + row + random.nextFloat();
                        at[2][p] = Flip3.WALL + layer + random.nextFloat();
                        mass[p] = 1f / PPC;
                    }
                }
            }
        }
        for (int k = seeded; k < slots; k++) {
            for (int a = 0; a < 3; a++) {
                at[a][k] = (N - 1) / 2f;
            }
        }
        double gNodes = G / CELL;
        double fall = Math.sqrt(2 * gNodes * DEPTH);
        double bulk = 25 * fall * fall;
        double dt = Flip3.stableStep(bulk, 1, 2.5 * fall, 0.3);
        int[] fluidParams = Flip3.params(dt, 0, -gNodes, 0, bulk, 1, 0, 0.1);
        double width = (N - 1) * CELL;
        double centre = width / 2;
        double surface = (Flip3.WALL + DEPTH) * CELL;

        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = new ParticleSimulation3(ParticleSimulation3.prepareWithSolid(context, N, N,
                     N, slots, true));
             BoxSimulation box = Boolean.getBoolean("exchange.cpuBox") ? BoxSimulation.onCpu(new BoxStep(1, 1)) : new BoxSimulation(context, new BoxStep(1, 1))) {
            water.load(at, new float[3][slots], mass, fluidParams);
            water.sizes(Sizes.withParcels(Sizes.params(1f / PPC, 1f / PPC / 8, 8, 3, 0.5, 1), CELL,
                    ParticleSimulation3.SIZES_EVERY, 0.15, 0.45, 0.6, 0.05, 0.5));
            CoupledWater fluid = new CoupledWater(water, dt, CELL, 1000, 1);
            fluid.solid(Solid.resting(0, 0, 0, 0, 0, 0));
            fluid.advance((int) Math.round(0.3 / dt));
            fluid.load(Solid.resting(0, 0, 0, 0, 0, 0), 0.3);
            box.start(new float[] {(float) centre}, new float[] {(float) (surface + 0.08)},
                    new float[] {(float) centre}, new float[1], new float[1], new float[1], new float[3][1],
                    new float[][] {{0}, {0}, {0}, {1}}, new float[][] {{0.15f}, {0.08f}, {0.15f}},
                    new float[] {Boxes.BOX_SHAPE}, new float[] {(float) (1 / (500 * 8 * 0.15 * 0.08 * 0.15))},
                    Boxes.params(EXCHANGE, 0, -G, 0, width, width, width));
            Coupling coupling = new Coupling(fluid,
                    new CoupledBoxes(box, h -> Boxes.params(h, 0, -G, 0, width, width, width)), 0, EXCHANGE);
            int steps = coupling.steps();
            int exchanges = 450;
            // The host's exchange, the device's, and the water's steps alone, one after another on the same water,
            // so the splash weighs on each alike.
            try (ChainedCoupling chained = new ChainedCoupling(context, water, dt, CELL, 1000, 1, box,
                    h -> Boxes.params(h, 0, -G, 0, width, width, width), EXCHANGE)) {
                for (int round = 0; round < 8; round++) {
                    long start = System.nanoTime();
                    coupling.advance(exchanges);
                    double host = (System.nanoTime() - start) / 1e6 / exchanges;

                    chained.restart();
                    start = System.nanoTime();
                    chained.advance(exchanges);
                    chained.solid();
                    double device = (System.nanoTime() - start) / 1e6 / exchanges;

                    start = System.nanoTime();
                    water.advance(steps * exchanges);
                    water.finish();
                    double alone = (System.nanoTime() - start) / 1e6 / exchanges;
                    water.sumLoad();                                  // the box owes nothing for those
                    water.finish();
                    System.out.printf("[exchange] %d steps of %.3f ms; ms an exchange: through the host %.3f, on the"
                                    + " device %.3f (%.0f%% of it), the water's steps alone %.3f%n",
                            steps, dt * 1000, host, device, 100 * device / host, alone);
                }
            }
        }
    }
}
