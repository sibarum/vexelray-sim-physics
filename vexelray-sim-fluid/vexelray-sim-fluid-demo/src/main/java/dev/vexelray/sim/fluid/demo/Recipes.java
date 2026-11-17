package dev.vexelray.sim.fluid.demo;

import dev.vexelray.framework.api.Configuration;
import dev.vexelray.framework.api.Provides;
import dev.vexelray.framework.shell.Appearance;
import dev.vexelray.gui.core.layout.Length;

/**
 * What the demo builds beyond its two parts, and nothing about when: {@code FluidDemoWiring} is generated from this,
 * from {@link Screen}, the window, and from {@link Physics}, the physics lane.
 *
 * <p>Nothing is shared between the two: everything crosses as a message ({@link Messages}), the feeds the steps are kept
 * in among them.
 */
@Configuration
final class Recipes {

    @Provides
    Appearance look() {
        return Appearance.of(Look.THEME, Length.rem(60), Length.rem(36));
    }
}
