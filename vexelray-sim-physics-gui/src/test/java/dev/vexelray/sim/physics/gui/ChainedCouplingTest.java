package dev.vexelray.sim.physics.gui;

import dev.supirvast.vastir.tools.GpuContext;
import dev.vexelray.sim.core.coupling.Load;
import dev.vexelray.sim.core.coupling.Solid;
import dev.vexelray.sim.fluid.gui.ParticleSimulation3;
import dev.vexelray.sim.fluid.particle.Flip3;
import dev.vexelray.sim.physics.CoupledBodies;
import dev.vexelray.sim.physics.Coupling;
import dev.vexelray.sim.rigid.box.BoxDiagnostics;
import dev.vexelray.sim.rigid.box.BoxStep;
import dev.vexelray.sim.rigid.box.Boxes;
import dev.vexelray.sim.rigid.gui.BoxSimulation;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * {@link ChainedCoupling}, the exchange kept on the device, held to {@link Coupling} over {@link CoupledWater} and
 * {@link CoupledBoxes}, the same exchange through the host: a box dropped into the water, then pushed along and turned
 * while it floats, each way, on two waters started alike. The water is chaotic and its sums are atomic, so the two
 * drift apart; they are held to each other only as closely as two runs of either are.
 *
 * <p>A GPU test, and seconds of simulated time, so {@code -Pphysics}.
 */
@Tag("physics")
class ChainedCouplingTest {

    private static final int N = 40;
    private static final double CELL = 1.0 / (N - 1);
    private static final double G = 9.81;
    private static final double WATER = 1000;
    private static final int PPC = 4;
    private static final int DEPTH = 14;
    private static final double HX = 0.15;
    private static final double HY = 0.08;
    private static final double HZ = 0.15;
    private static final double DENSITY = 0.5 * WATER;
    private static final double MASS = DENSITY * 8 * HX * HY * HZ;
    private static final double EXCHANGE = 0.002;
    private static final double WIDTH = (N - 1) * CELL;
    private static final double SURFACE = (Flip3.WALL + DEPTH) * CELL;

    /** Dropped, settling, then pushed along x and turned about y, then let go. */
    private static final double DROP = 0.2;
    private static final double FALL = 1.5;
    private static final double PUSHED = 0.3;
    private static final double AFTER = 0.5;
    private static final double[] PUSH = {3, 0, 0, 0, 12, 0};
    private static final double[] NONE = new double[6];

    /** Where the box is, a sample every {@link #EVERY} seconds. */
    private static final double EVERY = 0.05;

    @Test
    void theExchangeOnTheDeviceMovesTheBoxAsTheHostsDoes() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        try (GpuContext context = GpuContext.open()) {
            Solid[] host = run(context, false);
            Solid[] device = run(context, true);
            double worstY = 0;
            double worstX = 0;
            double worstTurn = 0;
            for (int k = 0; k < host.length; k++) {
                double turn = Math.toDegrees(2 * Math.acos(Math.min(1, Math.abs(host[k].qx() * device[k].qx()
                        + host[k].qy() * device[k].qy() + host[k].qz() * device[k].qz()
                        + host[k].qw() * device[k].qw()))));
                worstY = Math.max(worstY, Math.abs(host[k].y() - device[k].y()));
                worstX = Math.max(worstX, Math.abs(host[k].x() - device[k].x()));
                worstTurn = Math.max(worstTurn, turn);
                System.out.printf("[chained] t=%.2f s  host x %.4f y %.4f yaw %.1f°   device x %.4f y %.4f yaw %.1f°%n",
                        (k + 1) * EVERY, host[k].x(), host[k].y(), yaw(host[k]), device[k].x(), device[k].y(),
                        yaw(device[k]));
            }
            System.out.printf("[chained] apart at most: %.1f mm high, %.1f mm along, %.1f° turned%n", worstY * 1000,
                    worstX * 1000, worstTurn);
            Solid hostEnd = host[host.length - 1];
            Solid deviceEnd = device[device.length - 1];
            Solid beforePush = device[(int) Math.round((FALL) / EVERY) - 1];
            assertTrue(deviceEnd.x() - beforePush.x() > 0.05, "the held push moves the box along x: from "
                    + beforePush.x() + " to " + deviceEnd.x());
            assertTrue(Math.abs(yaw(deviceEnd) - yaw(beforePush)) > 10, "and turns it about y: from "
                    + yaw(beforePush) + "° to " + yaw(deviceEnd) + "°");
            // Two runs of the host's exchange drift apart by a few millimetres through a splash; a cell is 2.6 cm.
            assertEquals(hostEnd.y(), deviceEnd.y(), CELL / 2, "both float at the same height");
            assertEquals(hostEnd.x(), deviceEnd.x(), CELL, "both are pushed as far");
            assertEquals(yaw(hostEnd), yaw(deviceEnd), 10, "and turned as far");
            assertTrue(worstY < CELL, "and fall alike all the way: at most " + worstY + " m apart");
        }
    }

    private static double yaw(Solid s) {
        return Math.toDegrees(2 * Math.atan2(s.qy(), s.qw()));
    }

    /** The drop and the push, through the host's exchange or the device's, sampled every {@link #EVERY} seconds. */
    private static Solid[] run(GpuContext context, boolean onDevice) {
        int inside = N - 3;
        int count = inside * DEPTH * inside * PPC;
        float[][] at = new float[3][count];
        float[] mass = new float[count];
        Random random = new Random(1);
        int p = 0;
        for (int layer = 0; layer < inside; layer++) {
            for (int row = 0; row < DEPTH; row++) {
                for (int col = 0; col < inside; col++) {
                    for (int s = 0; s < PPC; s++, p++) {
                        int o = new int[] {0, 3, 5, 6}[s];
                        at[0][p] = Flip3.WALL + col + (((o) & 1) + 0.25f + 0.5f * random.nextFloat()) / 2;
                        at[1][p] = Flip3.WALL + row + (((o >> 1) & 1) + 0.25f + 0.5f * random.nextFloat()) / 2;
                        at[2][p] = Flip3.WALL + layer + (((o >> 2) & 1) + 0.25f + 0.5f * random.nextFloat()) / 2;
                        mass[p] = 1f / PPC;
                    }
                }
            }
        }
        double gNodes = G / CELL;
        double fall = Math.sqrt(2 * gNodes * DEPTH);
        double bulk = 25 * fall * fall;
        double dt = Flip3.stableStep(bulk, 1, 2.5 * fall, 0.3);
        try (ParticleSimulation3 water = new ParticleSimulation3(ParticleSimulation3.prepareWithSolid(context, N, N, N,
                count));
             BoxSimulation box = new BoxSimulation(context, new BoxStep(1, 1))) {
            water.load(at, new float[3][count], mass, Flip3.params(dt, 0, -gNodes, 0, bulk, 1));
            CoupledWater fluid = new CoupledWater(water, dt, CELL, WATER, 1);
            fluid.solid(Solid.resting(0, 0, 0, 0, 0, 0));
            fluid.advance((int) Math.round(0.5 / dt));
            fluid.load(Solid.resting(0, 0, 0, 0, 0, 0), 0.5);
            box.start(new float[] {(float) (WIDTH / 2)}, new float[] {(float) (SURFACE + HY + DROP)},
                    new float[] {(float) (WIDTH / 2)}, new float[1], new float[1], new float[1], new float[3][1],
                    new float[][] {{0}, {0}, {0}, {1}}, new float[][] {{(float) HX}, {(float) HY}, {(float) HZ}},
                    new float[] {Boxes.BOX_SHAPE}, new float[] {(float) (1 / MASS)},
                    Boxes.params(EXCHANGE, 0, -G, 0, WIDTH, WIDTH, WIDTH));
            java.util.function.DoubleFunction<int[]> params = h -> Boxes.params(h, 0, -G, 0, WIDTH, WIDTH, WIDTH);
            Solid[] out = new Solid[(int) Math.round((FALL + PUSHED + AFTER) / EVERY)];
            if (onDevice) {
                try (ChainedCoupling chained = new ChainedCoupling(context, water, dt, CELL, WATER, 1, box, params,
                        EXCHANGE)) {
                    int per = (int) Math.round(EVERY / chained.interval());
                    for (int k = 0; k < out.length; k++) {
                        double t = k * EVERY;
                        double[] a = t >= FALL && t < FALL + PUSHED ? PUSH : NONE;
                        chained.push(a[0], a[1], a[2], a[3], a[4], a[5]);
                        chained.advance(per);
                        out[k] = chained.solid();
                    }
                }
            } else {
                Pushed pushed = new Pushed(new CoupledBoxes(box, params), box);
                Coupling coupling = new Coupling(fluid, pushed, 0, EXCHANGE);
                int per = (int) Math.round(EVERY / coupling.interval());
                for (int k = 0; k < out.length; k++) {
                    double t = k * EVERY;
                    pushed.push = t >= FALL && t < FALL + PUSHED ? PUSH : NONE;
                    coupling.advance(per);
                    out[k] = box.solid(0);
                }
            }
            return out;
        }
    }

    /** The demo's held push, through the host: the box's mass times the push, and its inertia turned times the spin. */
    private static final class Pushed implements CoupledBodies {
        private final CoupledBodies boxes;
        private final BoxSimulation box;
        double[] push = NONE;

        Pushed(CoupledBodies boxes, BoxSimulation box) {
            this.boxes = boxes;
            this.box = box;
        }

        @Override
        public Solid solid(int body) {
            return boxes.solid(body);
        }

        @Override
        public void load(int body, Load water) {
            Solid s = boxes.solid(body);
            double[] t = BoxDiagnostics.momentum(new double[] {push[3], push[4], push[5]},
                    new double[] {s.qx(), s.qy(), s.qz(), s.qw()}, box.moment(body));
            double m = box.mass(body);
            boxes.load(body, new Load(water.fx() + m * push[0], water.fy() + m * push[1], water.fz() + m * push[2],
                    water.tx() + t[0], water.ty() + t[1], water.tz() + t[2]));
        }

        @Override
        public void advance(double seconds) {
            boxes.advance(seconds);
        }
    }
}
