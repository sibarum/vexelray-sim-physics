package dev.vexelray.sim.physics.demo;

import dev.vexelray.framework.api.VexelApp;
import dev.vexelray.framework.automation.AutomationStarter;
import dev.vexelray.framework.shell.VexelApplication;

/**
 * The fluid and the rigid bodies coupled, on screen: a box let go above water, held up by it, and the two drawn in one
 * picture. {@link Physics}, a component on a lane of its own, runs both and the coupling between them; {@link Screen},
 * a view on the GUI thread, is the window. {@code PhysicsDemoWiring}, which builds them in order, is generated from
 * those and from the annotation here.
 *
 * <pre>
 * PhysicsDemo                    the window
 * PhysicsDemo --automation=0     the window, driveable on a free port (ottermate reads it off stdout)
 * </pre>
 *
 * Needs {@code --enable-native-access=ALL-UNNAMED}; {@code mvn exec:exec} passes it.
 */
@VexelApp(name = PhysicsDemo.APP, title = PhysicsDemo.TITLE, width = PhysicsDemo.W, height = PhysicsDemo.H,
        starters = AutomationStarter.class)
public final class PhysicsDemo {

    /** The application's own name: its settings directory. */
    static final String APP = "physics-sim";

    static final String TITLE = "Physics experiments";

    /** First-run window size, in logical coordinates. */
    static final int W = 1280;
    static final int H = 820;

    private PhysicsDemo() {
    }

    public static void main(String[] args) {
        VexelApplication.run(new PhysicsDemoWiring(), args);
    }
}
