package dev.vexelray.sim.rigid.demo;

import dev.vexelray.framework.api.Draw;
import dev.vexelray.framework.api.Subscribe;
import dev.vexelray.framework.api.View;
import dev.vexelray.framework.core.WindowOpened;
import dev.vexelray.gui.core.Drawn;
import dev.vexelray.gui.core.Feed;
import dev.vexelray.gui.core.Frame;
import dev.vexelray.gui.core.Gui;
import dev.vexelray.gui.core.Node;
import dev.vexelray.gui.core.TechniqueView;
import dev.vexelray.gui.core.input.Shortcut;
import dev.vexelray.gui.core.layout.LayoutEnums.AlignItems;
import dev.vexelray.gui.core.layout.LayoutEnums.Direction;
import dev.vexelray.gui.core.layout.Length;
import dev.vexelray.gui.core.style.Role;
import dev.vexelray.gui.keymap.Keymap;
import dev.vexelray.gui.widget.Button;
import dev.vexelray.gui.widget.Inspector;
import dev.vexelray.gui.widget.TechniquePane;
import dev.vexelray.gui.widget.TitleBar;
import dev.vexelray.sim.core.gui.DemoLook;
import dev.vexelray.sim.core.gui.Orbit;
import dev.vexelray.sim.core.gui.OrbitControl;
import dev.vexelray.sim.rigid.demo.Messages.Act;
import dev.vexelray.sim.rigid.demo.Messages.Build;
import dev.vexelray.sim.rigid.demo.Messages.Pace;
import dev.vexelray.sim.rigid.demo.Messages.Press;
import dev.vexelray.sim.rigid.demo.Messages.Relax;
import dev.vexelray.sim.rigid.demo.Messages.Report;
import dev.vexelray.sim.rigid.demo.Messages.Showing;
import dev.vexelray.sim.rigid.demo.Messages.Shown;
import dev.vexelray.sim.rigid.gui.RigidRunner;
import dev.vexelray.sim.rigid.gui.RigidTechnique;
import dev.vexelray.sim.rigid.gui.Shape;
import dev.vexelray.sim.rigid.sphere.SphereStep;
import sibarum.atchung.Sender;
import sibarum.kronometer.Ratio;
import sibarum.tactroller.api.Key;

/**
 * The window: the picture on the left, the panel on the right, and the keys. A {@code @View}, so it runs on the GUI
 * thread: what the user asks for is held here ({@link Controls}) and told to {@link Physics} as messages, and the
 * readings it reports are shown as they come.
 *
 * <h2>The picture</h2>
 *
 * Each simulation keeps its steps in a feed of its own ({@link Shown}); this binds the feed in a {@link RigidTechnique}
 * of its own, in a {@link TechniqueView} the picture's pane shows, and says so ({@link Showing}), so the feeds before
 * it may go. The host draws it: the newest step the feed has landed, waited for inside the GPU, so the frame never
 * waits for physics.
 *
 * <h2>Two clocks</h2>
 *
 * The world runs on its own time, which the physics lane keeps; when steps get slow the world slows, and its readings
 * say by how much. Everything here, the panel and the camera among it, is on the wall's time and never slows with the
 * world. The asked half ({@link #draw}) blends each body from the newest step's last position to its next by how much
 * of a step's wall time has passed since the step was handed over, so the bodies move between steps rather than jump.
 */
@View
final class Screen implements AutoCloseable {

    /**
     * What the asked half reads: the view the pane shows and the feed it binds, a step's wall time at the running speed,
     * the squash, and whether the world is held. {@link #NONE} until the first simulation is shown.
     */
    record Scene(TechniqueView view, Feed feed, long stepNanos, float squash, boolean paused) {
        static final Scene NONE = new Scene(null, null, 1, 0, false);
    }

    /** The asked half's state: replaced, never changed in place. */
    Scene scene = Scene.NONE;

    private final Gui gui;
    private final Sender<Build> build;
    private final Sender<Relax> relax;
    private final Sender<Pace> pace;
    private final Sender<Showing> showing;
    private final Sender<Inspector.Values> told;
    private final Controls controls = new Controls();
    private final Orbit orbit = new Orbit();
    private final Node canvas;
    private final OrbitControl orbitControl;
    private final Readings readings;
    private final Panel panel;
    private Report last = Report.waiting(Scenario.BIG_PILE, "");

    Screen(Gui gui, Keymap keys, TitleBar titleBar, Sender<Build> build, Sender<Relax> relax, Sender<Pace> pace,
           Sender<Showing> showing, Sender<Inspector.Values> told, Sender<Press> press) {
        this.gui = gui;
        this.build = build;
        this.relax = relax;
        this.pace = pace;
        this.showing = showing;
        this.told = told;
        // Both shapes' shaders are made off this thread now, long before the first step of either is drawn.
        RigidTechnique.prepare(Shape.SPHERES);
        RigidTechnique.prepare(Shape.BOXES);

        canvas = gui.column()
                .width(Length.grow(1f)).height(Length.FILL)
                .corner(DemoLook.CORNER)
                .clip(true)
                .background(gui.theme().color(Role.WELL));
        gui.landmark("view", canvas);
        orbitControl = new OrbitControl(gui, canvas, orbit);
        readings = new Readings(gui);
        panel = new Panel(gui, readings);

        Node body = gui.row()
                .width(Length.FILL).height(Length.grow(1f))
                .gap(DemoLook.GAP).padding(DemoLook.WIDE, DemoLook.WIDE)
                .alignItems(AlignItems.STRETCH)
                .children(canvas, panel.node());
        gui.root().direction(Direction.COLUMN)
                .background(gui.theme().color(Role.PAGE))
                .children(titleBar.node(), body);

        keys.action("rigid.pause", "Pause, or run on", Shortcut.of(Key.SPACE)).sends(press, new Press(Act.PAUSE));
        keys.action("rigid.reset", "Start the scenario again", Shortcut.of(Key.R)).sends(press, new Press(Act.RESET));
        keys.action("rigid.next", "The next scenario", Shortcut.of(Key.N)).sends(press, new Press(Act.NEXT_SCENARIO));
        keys.action("rigid.faster", "Faster", Shortcut.of(Key.EQUAL)).sends(press, new Press(Act.FASTER));
        keys.action("rigid.slower", "Slower", Shortcut.of(Key.MINUS)).sends(press, new Press(Act.SLOWER));
        keys.action("rigid.home", "The camera home", Shortcut.of(Key.H)).sends(press, new Press(Act.HOME));
    }

    /** The window is up, and the physics lane with it: the first simulation, at the speed the controls say. */
    @Subscribe
    public void opened(WindowOpened m) {
        told.send(panel.values(controls));
        sendPace();
        sendBuild(false);
    }

    /** A key or a button. */
    @Subscribe
    public void press(Press p) {
        switch (p.act()) {
            case PAUSE -> {
                controls.paused = !controls.paused;
                panel.paused(controls.paused);
                sendPace();
            }
            case RESET -> sendBuild(false);
            case NEXT_SCENARIO -> {
                controls.scenario = controls.nextScenario();
                sendBuild(false);
            }
            case FASTER -> {
                controls.speed = controls.faster();
                sendPace();
            }
            case SLOWER -> {
                controls.speed = controls.slower();
                sendPace();
            }
            case HOME -> orbit.home();
        }
        told.send(panel.values(controls));
    }

    /** The transport's buttons, which announce their presses. */
    @Subscribe
    public void pressed(Button.Pressed b) {
        if (b.button().equals(panel.reset().address())) {
            press(new Press(Act.RESET));
        } else if (b.button().equals(panel.pause().address())) {
            press(new Press(Act.PAUSE));
        }
    }

    /** A row the user changed: a new shape is built, a new setting is told, the squash is the picture's own. */
    @Subscribe
    public void edited(Inspector.Edited e) {
        if (!e.inspector().equals(panel.address())) {
            return;
        }
        Object v = e.value();
        switch (e.property()) {
            case Panel.SCENARIO -> {
                controls.scenario = (Scenario) v;
                sendBuild(false);
            }
            case Panel.SOLVE -> {
                controls.solve = (SphereStep.Solve) v;
                sendBuild(true);
            }
            case Panel.SUBSTEPS -> {
                controls.substeps = (Integer) v;
                sendBuild(true);
            }
            case Panel.ITERATIONS -> {
                controls.iterations = (Integer) v;
                sendBuild(true);
            }
            case Panel.RUNS_ON -> {
                controls.backend = (RigidRunner.Backend) v;
                sendBuild(true);
            }
            case Panel.RELAXATION -> {
                controls.solver = (Controls.Solver) v;
                sendRelax();
            }
            case Panel.RESTITUTION -> {
                controls.restitution = (Double) v;
                sendRelax();
            }
            case Panel.FRICTION -> {
                controls.friction = (Double) v;
                sendRelax();
            }
            case Panel.ROLLING -> {
                controls.rolling = (Double) v;
                sendRelax();
            }
            case Panel.SPEED -> {
                controls.speed = (Ratio) v;
                sendPace();
            }
            case Panel.SQUASH -> {
                controls.squash = (Double) v;
                scene = new Scene(scene.view(), scene.feed(), scene.stepNanos(), (float) controls.squash,
                        scene.paused());
            }
            default -> {
            }
        }
    }

    /** A new simulation's feed: a technique and a view of their own, shown in place of the last. */
    @Subscribe
    public void shown(Shown s) {
        TechniqueView.Params params = new TechniqueView.Params();
        RigidTechnique technique = new RigidTechnique(s.shape(), s.bodies(), new double[] {s.sx(), s.sy(), s.sz()},
                orbit, params);
        TechniqueView view = TechniqueView.of(params, technique).bind(technique, RigidTechnique.SHOWN, s.feed());
        canvas.arrange(new TechniquePane(gui, view).node());
        TechniqueView before = scene.view();
        scene = new Scene(view, s.feed(), scene.stepNanos(), (float) controls.squash, controls.paused);
        if (before != null) {
            before.close();
        }
        showing.send(new Showing(s.generation()));
    }

    /** The readings, as the physics lane last measured them. */
    @Subscribe
    public void report(Report r) {
        last = r;
        if (r.stepNanos() > 0 && r.stepNanos() != scene.stepNanos()) {
            scene = new Scene(scene.view(), scene.feed(), r.stepNanos(), scene.squash(), scene.paused());
        }
        readings.show(r, controls.paused);
    }

    /**
     * The asked half, every frame: each body blended from the newest step's last position to its own by how much of a
     * step's wall time has passed since the step was handed over, and the squash. While the world runs it asks for the
     * next frame, since the bodies move between steps; held, it asks for none, and a turn of the camera, which is
     * input, wakes the window itself.
     */
    @Draw
    public static long draw(Scene s, Frame frame, Drawn out) {
        if (s.view() == null) {
            return Frame.NEVER;
        }
        int slot = s.feed().newest();
        if (slot >= 0) {
            long since = frame.monoNanos() - s.feed().stamp(slot);
            float alpha = s.paused() || since >= s.stepNanos() ? 1f : since <= 0 ? 0f : (float) since / s.stepNanos();
            out.param(s.view(), RigidTechnique.ALPHA, alpha);
        }
        out.param(s.view(), RigidTechnique.SQUASH, s.squash());
        return s.paused() ? Frame.NEVER : frame.presentNanos();
    }

    private void sendBuild(boolean carry) {
        Controls c = controls;
        build.send(new Build(c.scenario, c.solve, c.substeps, c.iterations, carry, c.solver.omega, c.solver.averaged,
                c.restitution, c.friction, c.rolling, c.backend));
    }

    private void sendRelax() {
        Controls c = controls;
        relax.send(new Relax(c.solver.omega, c.solver.averaged, c.restitution, c.friction, c.rolling));
    }

    private void sendPace() {
        pace.send(new Pace(controls.speed.num(), controls.speed.den(), controls.paused));
        scene = new Scene(scene.view(), scene.feed(), scene.stepNanos(), scene.squash(), controls.paused);
        readings.show(last, controls.paused);
    }

    /** The picture's view, the orbit's input and the panel; the feeds are the physics lane's to close. */
    @Override
    public void close() {
        if (scene.view() != null) {
            scene.view().close();
        }
        orbitControl.close();
        panel.close();
    }
}
