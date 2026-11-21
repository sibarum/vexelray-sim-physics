package dev.vexelray.sim.physics.gui;

import dev.supirvast.vastir.tools.NativeTools;
import dev.vexelray.sim.core.gui.Orbit;
import dev.vexelray.sim.fluid.gui.SurfaceTechnique;
import dev.vexelray.sim.rigid.gui.RigidTechnique;
import dev.vexelray.sim.rigid.gui.Shape;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * The water's shader with the box's picture as what its rays meet, as the coupled demo draws it, checked before any
 * window exists: the two are made by different modules, and a fragment stage the driver refuses shows up only as a
 * pipeline that fails to build when the demo first shows a step.
 */
class SeenThroughWaterTest {

    @Test
    void theWaterTracingTheBoxValidates() {
        NativeTools tools = new NativeTools();
        assumeTrue(tools.isAvailable(), "native SPIR-V tools not bundled for this platform");
        double[] extent = {0.8, 0.8, 0.8};
        double[] light = RigidTechnique.light();
        SurfaceTechnique water = new SurfaceTechnique(new SurfaceTechnique.Grid(40, 40, 40, 1, 256), new Orbit(),
                RigidTechnique.FOCAL_LENGTH, new SurfaceTechnique.Surroundings(
                        RigidTechnique.surroundings(Shape.BOXES, "boxes", SurfaceTechnique.SURROUNDINGS_BINDING, 1,
                                extent), light[0], light[1], light[2], RigidTechnique.ambient()));
        NativeTools.ValidationResult result = tools.validate(water.fragmentSpirv());
        assertTrue(result.valid(), () -> "spirv-val rejected the water tracing the box:\n" + result.output());
    }

    @Test
    void theWaterAloneValidates() {
        NativeTools tools = new NativeTools();
        assumeTrue(tools.isAvailable(), "native SPIR-V tools not bundled for this platform");
        SurfaceTechnique water = new SurfaceTechnique(new SurfaceTechnique.Grid(40, 40, 40, 1), new Orbit());
        NativeTools.ValidationResult result = tools.validate(water.fragmentSpirv());
        assertTrue(result.valid(), () -> "spirv-val rejected the water:\n" + result.output());
    }
}
