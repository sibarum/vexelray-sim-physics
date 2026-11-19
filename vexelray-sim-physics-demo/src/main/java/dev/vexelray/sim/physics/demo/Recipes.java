package dev.vexelray.sim.physics.demo;

import dev.vexelray.framework.api.Configuration;
import dev.vexelray.framework.api.Provides;
import dev.vexelray.framework.shell.Appearance;
import dev.vexelray.gui.core.layout.Length;
import dev.vexelray.sim.core.gui.DemoLook;

/**
 * What the demo builds beyond its two parts, {@link Screen} and {@link Physics}, which share nothing: everything crosses
 * as a message ({@link Messages}), the feeds the pictures are kept in among them.
 */
@Configuration
final class Recipes {

    @Provides
    Appearance look() {
        return Appearance.of(DemoLook.THEME, Length.rem(60), Length.rem(36));
    }
}
