package dev.vexelray.sim.physics.gui;

import dev.vexelray.sim.core.coupling.Load;
import dev.vexelray.sim.core.coupling.Solid;
import dev.vexelray.sim.fluid.gui.ParticleSimulation3;
import dev.vexelray.sim.physics.CoupledFluid;

/**
 * vexelray-sim-fluid's three-dimensional water ({@link ParticleSimulation3}, made with a solid) as a
 * {@link dev.vexelray.sim.physics.Coupling} runs it: the contract's metres and kilograms to the fluid's nodes and rest
 * density, and back.
 */
public final class CoupledWater implements CoupledFluid {

    private final ParticleSimulation3 water;
    private final double step;
    private final double cell;
    private final double density;
    private final double rho0;

    /**
     * @param water   the fluid, made with a solid ({@code ParticleSimulation3.prepareWithSolid}) and loaded
     * @param step    the length of its step, in seconds, as its parameters have it
     * @param cell    its node spacing, in metres: the box it runs in, from the origin, is {@code (n − 1)·cell} across
     * @param density the water's density at rest, in kilograms a cubic metre
     * @param rho0    its rest density in the fluid's own units, as its parameters have it
     */
    public CoupledWater(ParticleSimulation3 water, double step, double cell, double density, double rho0) {
        this.water = water;
        this.step = step;
        this.cell = cell;
        this.density = density;
        this.rho0 = rho0;
    }

    @Override
    public double step() {
        return step;
    }

    @Override
    public void solid(Solid solid) {
        water.solid(solid, cell);
    }

    @Override
    public void advance(int steps) {
        water.advance(steps);
    }

    @Override
    public Load load(Solid solid, double seconds) {
        return water.load(solid, cell, density, rho0, seconds);
    }
}
