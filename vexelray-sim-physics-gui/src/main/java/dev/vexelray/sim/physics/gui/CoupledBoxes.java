package dev.vexelray.sim.physics.gui;

import dev.vexelray.sim.core.coupling.Load;
import dev.vexelray.sim.core.coupling.Solid;
import dev.vexelray.sim.physics.CoupledBodies;
import dev.vexelray.sim.rigid.gui.BoxSimulation;

import java.util.function.DoubleFunction;

/**
 * vexelray-sim-rigid's boxes ({@link BoxSimulation}) as a {@link dev.vexelray.sim.physics.Coupling} runs them: a step of
 * the boxes is one interval, so their parameters are made again for the interval's length the first time it is asked
 * for, and whenever it changes.
 */
public final class CoupledBoxes implements CoupledBodies {

    private final BoxSimulation boxes;
    private final DoubleFunction<int[]> params;
    private double sized = Double.NaN;

    /**
     * @param boxes  the boxes, started
     * @param params their parameters for a step of so many seconds ({@code Boxes.params}): gravity, the walls, friction
     */
    public CoupledBoxes(BoxSimulation boxes, DoubleFunction<int[]> params) {
        this.boxes = boxes;
        this.params = params;
    }

    @Override
    public Solid solid(int body) {
        return boxes.solid(body);
    }

    @Override
    public void load(int body, Load load) {
        boxes.load(body, load);
    }

    @Override
    public void advance(double seconds) {
        if (seconds != sized) {
            boxes.params(params.apply(seconds));
            sized = seconds;
        }
        boxes.stepAndWait();
    }
}
