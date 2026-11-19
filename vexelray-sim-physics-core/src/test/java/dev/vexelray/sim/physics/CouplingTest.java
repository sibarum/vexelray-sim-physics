package dev.vexelray.sim.physics;

import dev.vexelray.sim.core.coupling.Load;
import dev.vexelray.sim.core.coupling.Solid;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;

/**
 * The coupling with stand-ins on both sides, on the host: the order an interval runs in, the interval made of whole
 * fluid steps, and a box held up by a hydrostatic fluid settling where Archimedes says.
 */
class CouplingTest {

    private static final double G = 9.81;
    private static final double WATER = 1000;

    @Test
    void anIntervalIsWholeFluidStepsRunOneWayRound() {
        List<String> calls = new ArrayList<>();
        CoupledFluid fluid = new CoupledFluid() {
            @Override
            public double step() {
                return 0.0003;
            }

            @Override
            public void solid(Solid solid) {
                calls.add("fluid.solid");
            }

            @Override
            public void advance(int steps) {
                calls.add("fluid.advance " + steps);
            }

            @Override
            public Load load(Solid solid, double seconds) {
                calls.add("fluid.load");
                return new Load(0, 1, 0, 0, 0, 0);
            }
        };
        CoupledBodies bodies = new CoupledBodies() {
            @Override
            public Solid solid(int body) {
                calls.add("bodies.solid " + body);
                return Solid.resting(0, 0, 0, 1, 1, 1);
            }

            @Override
            public void load(int body, Load load) {
                calls.add("bodies.load " + body + " " + load.fy());
            }

            @Override
            public void advance(double seconds) {
                calls.add(String.format("bodies.advance %.4f", seconds));
            }
        };
        Coupling coupling = new Coupling(fluid, bodies, 2, 0.001);
        assertEquals(3, coupling.steps(), "a millisecond is three steps of 0.3 ms, as near as whole steps come");
        assertEquals(0.0009, coupling.interval(), 1e-15);
        coupling.advance(1);
        assertEquals(List.of("bodies.solid 2", "fluid.solid", "fluid.advance 3", "fluid.load", "bodies.load 2 1.0",
                "bodies.advance 0.0009"), calls);
        assertEquals(0.0009, coupling.time(), 1e-15);
        assertEquals(1, coupling.load().fy());
        assertThrows(IllegalArgumentException.class, () -> new Coupling(fluid, bodies, 0, 0));
    }

    @Test
    void aBoxHeldUpByAStillFluidSettlesWhereArchimedesSays() {
        // Water below y = 0, still: the load is the weight of the water displaced, with a little drag to settle it.
        double surface = 0;
        double drag = 400;
        CoupledFluid water = new CoupledFluid() {
            Solid held;

            @Override
            public double step() {
                return 0.0005;
            }

            @Override
            public void solid(Solid solid) {
                held = solid;
            }

            @Override
            public void advance(int steps) {
            }

            @Override
            public Load load(Solid solid, double seconds) {
                assertSame(held, solid, "the load is asked of the solid the fluid was told");
                double under = Math.clamp(surface - (solid.y() - solid.hy()), 0, 2 * solid.hy());
                double lift = WATER * G * 4 * solid.hx() * solid.hz() * under - drag * solid.v();
                return new Load(0, lift, 0, 0, 0, 0);
            }
        };
        double hx = 0.15;
        double hy = 0.08;
        double mass = 0.5 * WATER * 8 * hx * hy * hx;
        double[] state = {hy, 0};   // the centre's height and its speed: let go with its bottom on the surface
        double[] force = {0};
        CoupledBodies box = new CoupledBodies() {
            @Override
            public Solid solid(int body) {
                return new Solid(0, state[0], 0, 0, 0, 0, 1, hx, hy, hx, 0, state[1], 0, 0, 0, 0);
            }

            @Override
            public void load(int body, Load load) {
                force[0] = load.fy();
            }

            @Override
            public void advance(double seconds) {
                state[1] += seconds * (force[0] / mass - G);
                state[0] += seconds * state[1];
            }
        };
        Coupling coupling = new Coupling(water, box, 0, 0.001);
        coupling.run(5);
        assertEquals(5, coupling.time(), 1e-9);
        // Half its height under: its centre at the surface.
        assertEquals(surface, coupling.solid().y(), 1e-4, "it floats with half its height under");
        assertEquals(mass * G, coupling.load().fy(), 1e-2 * mass * G, "held up by its own weight of water");
    }
}
