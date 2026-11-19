package dev.vexelray.sim.rigid.gui;

import dev.vexelray.sim.core.coupling.Load;
import dev.vexelray.sim.core.coupling.Solid;
import dev.vexelray.sim.rigid.box.BoxStep;
import dev.vexelray.sim.rigid.box.Boxes;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;

/**
 * The bodies' side of the boundary contract, on the CPU: a force and torque from outside move a box as Newton says, and
 * the box tells a fluid where it is and how it moves.
 */
class ExternalLoadTest {

    @Test
    void aLoadFromOutsideMovesAndTurnsTheBox() {
        try (BoxSimulation box = BoxSimulation.onCpu(new BoxStep(1, 1))) {
            double h = 0.01;
            double mass = 2;
            float half = 0.1f;
            box.start(new float[] {1}, new float[] {1}, new float[] {1}, new float[1], new float[1], new float[1],
                    new float[3][1], new float[][] {{0}, {0}, {0}, {1}}, new float[][] {{half}, {half}, {half}},
                    new float[] {Boxes.BOX_SHAPE}, new float[] {(float) (1 / mass)},
                    Boxes.params(h, 0, 0, 0, 2, 2, 2));
            Solid before = box.solid(0);
            assertEquals(1, before.y(), 1e-6);
            assertEquals(1, before.qw(), 1e-6);
            assertEquals(half, before.hx(), 1e-6);

            // 4 N along y and 0.02 N·m about z, for ten steps of 10 ms.
            box.load(0, new Load(0, 4, 0, 0, 0, 0.02));
            for (int k = 0; k < 10; k++) {
                box.stepAndWait();
            }
            Solid after = box.solid(0);
            assertEquals(4 / mass * 0.1, after.v(), 1e-5, "v = F t / m");
            // A cube's moment about any axis is m (2h)² / 6 = 2 · 0.04 / 6; ω = τ t / I.
            double moment = mass * 4 * half * half / 6;
            assertEquals(0.02 * 0.1 / moment, after.oz(), 1e-3, "ω = τ t / I");
            assertEquals(0, after.u(), 1e-6);
        }
    }
}
