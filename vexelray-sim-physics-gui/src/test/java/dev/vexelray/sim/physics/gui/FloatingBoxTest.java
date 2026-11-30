package dev.vexelray.sim.physics.gui;

import dev.supirvast.vastir.tools.GpuContext;
import dev.vexelray.sim.core.coupling.Load;
import dev.vexelray.sim.core.coupling.Solid;
import dev.vexelray.sim.fluid.gui.ParticleSimulation3;
import dev.vexelray.sim.fluid.particle.Flip3;
import dev.vexelray.sim.physics.Coupling;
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
 * One body in water, judged against Archimedes: a box at half the water's density, let go at the surface of water at
 * rest, settles with half its height under, where the weight of the water it displaces is its own.
 *
 * <p>The fluid (vexelray-sim-fluid's three-dimensional MLS-MPM) and the box (vexelray-sim-rigid's) are coupled through
 * the boundary contract alone (sim-core's {@link Solid} and {@link Load}) by a {@link Coupling}, every
 * {@link #EXCHANGE} seconds: the box says where it is and how it moves, the fluid runs the interval with the box held
 * there and tells what it did to it, and the box runs the interval with that load on it. Neither simulation knows the
 * other.
 *
 * <p>A GPU test, on a device of its own, and seconds of simulated time, so {@code -Pphysics}.
 */
@Tag("physics")
class FloatingBoxTest {

    /** Nodes along each side of the fluid's box. */
    private static final int N = 40;
    /** The node spacing, in metres: the box is a metre across. */
    private static final double CELL = 1.0 / (N - 1);
    private static final double G = 9.81;
    private static final double WATER = 1000;
    private static final int PPC = Integer.getInteger("float.ppc", 8);
    /** The water's depth at rest, in cells. */
    private static final int DEPTH = 14;

    /** The floating box: 30 cm square, 16 cm high, half the water's density. */
    private static final double HX = 0.15;
    private static final double HY = 0.08;
    private static final double HZ = 0.15;
    private static final double DENSITY = 0.5 * WATER;

    /**
     * How often the two simulations exchange a solid and a load: as the demo does. Measured 2026-11-20 at 2 ms against
     * 1 ms, for boxes at a quarter, a half and nine tenths of the water's density: each settles to the same tenth of a
     * millimetre, and lifted the same to a tenth of a newton.
     */
    private static final double EXCHANGE = 0.002;
    private static final double SETTLE_WATER = 0.5;
    private static final double FLOAT = 3.0;
    private static final double MEASURE = 1.0;

    @Test
    void aBoxOfHalfTheWatersDensityFloatsHalfUnder() {
        assumeTrue(GpuContext.isAvailable(), "no GPU here");
        int inside = N - 3;
        float[][] at = new float[3][inside * DEPTH * inside * PPC];
        float[] mass = new float[at[0].length];
        Random random = new Random(1);
        int p = 0;
        for (int layer = 0; layer < inside; layer++) {
            for (int row = 0; row < DEPTH; row++) {
                for (int col = 0; col < inside; col++) {
                    for (int s = 0; s < PPC; s++, p++) {
                        at[0][p] = Flip3.WALL + col + octant(s, 0, random);
                        at[1][p] = Flip3.WALL + row + octant(s, 1, random);
                        at[2][p] = Flip3.WALL + layer + octant(s, 2, random);
                        mass[p] = 1f / PPC;
                    }
                }
            }
        }
        // The fluid in its own units: lengths in nodes, rest density 1. Sound at five times the fastest fall, as the
        // demo's water has it, and the step the Courant number allows.
        double gNodes = G / CELL;
        double fall = Math.sqrt(2 * gNodes * DEPTH);
        double sound = 5 * fall;
        double bulk = sound * sound;
        double dt = Flip3.stableStep(bulk, 1, 2.5 * fall, 0.3);
        int[] fluidParams = Flip3.params(dt, 0, -gNodes, 0, bulk, 1);

        double width = (N - 1) * CELL;
        double bodyMass = DENSITY * 8 * HX * HY * HZ;
        // The surface at rest, and where the box's bottom starts: on it.
        double surface = (Flip3.WALL + DEPTH) * CELL;
        double centre = width / 2;

        try (GpuContext context = GpuContext.open();
             ParticleSimulation3 water = new ParticleSimulation3(ParticleSimulation3.prepareWithSolid(context, N, N,
                     N, at[0].length));
             BoxSimulation box = new BoxSimulation(context, new BoxStep(1, 1))) {
            water.load(at, new float[3][at[0].length], mass, fluidParams);
            CoupledWater fluid = new CoupledWater(water, dt, CELL, WATER, 1);
            fluid.solid(Solid.resting(0, 0, 0, 0, 0, 0));                  // nothing in the water while it settles
            fluid.advance((int) Math.round(SETTLE_WATER / dt));
            fluid.load(Solid.resting(0, 0, 0, 0, 0, 0), SETTLE_WATER);       // and nothing owed to it

            box.start(new float[] {(float) centre}, new float[] {(float) (surface + HY)},
                    new float[] {(float) centre}, new float[1], new float[1], new float[1], new float[3][1],
                    new float[][] {{0}, {0}, {0}, {1}}, new float[][] {{(float) HX}, {(float) HY}, {(float) HZ}},
                    new float[] {Boxes.BOX_SHAPE}, new float[] {(float) (1 / bodyMass)},
                    Boxes.params(EXCHANGE, 0, -G, 0, width, width, width));
            Coupling coupling = new Coupling(fluid,
                    new CoupledBoxes(box, h -> Boxes.params(h, 0, -G, 0, width, width, width)), 0, EXCHANGE);
            double interval = coupling.interval();

            int exchanges = (int) Math.round(FLOAT / interval);
            int measured = (int) Math.round(MEASURE / interval);
            double heightSum = 0;
            double liftSum = 0;
            double highest = Double.NEGATIVE_INFINITY;
            double lowest = Double.POSITIVE_INFINITY;
            Solid solid = null;
            for (int k = 0; k < exchanges; k++) {
                coupling.advance(1);
                solid = coupling.solid();
                Load load = coupling.load();
                if (k >= exchanges - measured) {
                    heightSum += solid.y();
                    liftSum += load.fy();
                    highest = Math.max(highest, solid.y());
                    lowest = Math.min(lowest, solid.y());
                }
                if (k % 250 == 0) {
                    System.out.printf("[float] t=%.3f s  y=%.4f m  v=%+.3f m/s  lift %.1f N of weight %.1f N%n",
                            k * interval, solid.y(), solid.v(), load.fy(), bodyMass * G);
                }
            }
            double height = heightSum / measured;
            double lift = liftSum / measured;
            // Where Archimedes puts it: under by its density's share of its height, below a surface raised by the
            // water it displaces over the box's floor.
            double draft = DENSITY / WATER * 2 * HY;
            double floor = (N - 3) * CELL * (N - 3) * CELL;
            double raised = surface + draft * 4 * HX * HZ / floor;
            double expected = raised - draft + HY;
            System.out.printf("[float] settled at y=%.4f m (%.4f .. %.4f over the last %.1f s); Archimedes says %.4f;"
                            + " off by %.2f cells, %.0f%% of the draft. Lift %.1f N against a weight of %.1f N%n",
                    height, lowest, highest, MEASURE, expected, (height - expected) / CELL,
                    100 * (height - expected) / draft, lift, bodyMass * G);
            assertTrue(Double.isFinite(height), "the box's height is a number");
            assertTrue(Math.abs(solid.qw()) > 0.99, "the box floats flat, not turned over: " + solid);
            // Measured 2026-11-18 at 40³: a quarter of a cell deep (6.5 mm of an 8 cm draft), settled within a fifth of a
            // cell, while the fluid saw the box as the nodes inside it. With the band outside it (Flip3.BAND, 2026-11-29),
            // 0.09 of a cell high. Where a node falls against the surface still moves it; half a cell is the most that
            // should cost.
            assertEquals(expected, height, CELL / 2, "the box floats where Archimedes says, to within half a cell");
            assertEquals(bodyMass * G, lift, 0.05 * bodyMass * G, "the water holds up its weight, on average");
            assertTrue(highest - lowest < CELL / 2, "and it has settled: it moves less than half a cell in a second");
        }
    }

    /** Where in its cell a particle starts, one octant each of eight, jittered, as the demo's three-dimensional water. */
    private static float octant(int s, int axis, Random random) {
        // Four a cell take every other octant, a tetrahedron's, so each axis has two below its middle and two above.
        int o = PPC == 4 ? new int[] {0, 3, 5, 6}[s] : s;
        return (((o >> axis) & 1) + 0.25f + 0.5f * random.nextFloat()) / 2;
    }
}
