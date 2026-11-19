package dev.vexelray.sim.fluid.demo;

import dev.vexelray.framework.api.Draw;
import dev.vexelray.framework.api.Subscribe;
import dev.vexelray.framework.api.View;
import dev.vexelray.gui.core.app.Settings;
import dev.vexelray.framework.core.Timer;
import dev.vexelray.gui.core.Drawn;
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
import dev.vexelray.gui.widget.TechniquePane;
import dev.vexelray.gui.widget.TitleBar;
import dev.vexelray.sim.core.gui.Orbit;
import dev.vexelray.sim.core.gui.OrbitControl;
import dev.vexelray.sim.fluid.demo.Messages.Act;
import dev.vexelray.sim.fluid.demo.Messages.Beat;
import dev.vexelray.sim.fluid.demo.Messages.Clock;
import dev.vexelray.sim.fluid.demo.Messages.Kind;
import dev.vexelray.sim.fluid.demo.Messages.Look;
import dev.vexelray.sim.fluid.demo.Messages.Pace;
import dev.vexelray.sim.fluid.demo.Messages.Press;
import dev.vexelray.sim.fluid.demo.Messages.Report;
import dev.vexelray.sim.fluid.demo.Messages.Showing;
import dev.vexelray.sim.fluid.demo.Messages.Shown;
import dev.vexelray.sim.fluid.demo.Messages.Start;
import dev.vexelray.sim.fluid.demo.Messages.Step;
import dev.vexelray.sim.fluid.demo.Messages.Tune;
import dev.vexelray.sim.fluid.gui.FieldTechnique;
import dev.vexelray.sim.fluid.gui.Scales;
import dev.vexelray.sim.fluid.gui.SurfaceTechnique;
import dev.vexelray.surface.Surface;
import sibarum.atchung.Sender;
import sibarum.tactroller.api.Key;

import java.time.Duration;

import static dev.vexelray.sim.fluid.demo.Readout.Line;

/**
 * The window: the list of scenarios, the picture, and the dock of settings and readings beside it, and every key. A
 * {@code @View}, so it runs on the GUI thread: what the user asks for is held here ({@link Controls}) and told to
 * {@link Physics} as messages, and the readings it reports are shown as they come.
 *
 * <h2>The picture</h2>
 *
 * Each feed the physics lane keeps steps in ({@link Shown}) is bound in a technique of its own, in a
 * {@link TechniqueView} a pane shows: the three-dimensional water's grid marched as a surface ({@link SurfaceTechnique}),
 * or a flat picture's planes coloured by a view ({@link FieldTechnique}). The host draws it: the newest step the feed
 * has landed, waited for inside the GPU, so the frame never waits for physics. Once a new feed is shown, the physics
 * lane is told ({@link Showing}), and the feeds before it may go.
 *
 * <h2>The beat</h2>
 *
 * The panel asks the controls what applies and shows what the physics lane last reported; the controls change under
 * the panel's editors, the keys and the buttons. So a {@link Beat} from the framework's {@link Timer}, twenty times a
 * second, brings the panel up to date and tells the physics lane whatever changed since the last, as the 0.1 demo did
 * every frame.
 *
 * <p><b>Nothing jumps.</b> A view change blends the two colourings over a few frames ({@link #draw}). The scales never
 * refit to the data, so growth shows as growth.
 */
@View
final class Screen implements AutoCloseable {

    private static final long VIEW_FADE_NANOS = 180_000_000L;
    private static final Duration BEAT = Duration.ofMillis(50);

    /**
     * What the asked half reads: the flat picture's view, the view it fades from and to and since when, and the scales
     * its colours span. {@link #NONE} until the first flat picture is shown.
     */
    record Scene(TechniqueView flat, int from, int to, long fadeStart, Scales scales) {
        static final Scene NONE = new Scene(null, 0, 0, Long.MIN_VALUE, null);
    }

    /** The asked half's state: replaced, never changed in place. */
    Scene scene = Scene.NONE;

    private final Gui gui;
    private final Sender<Start> start;
    private final Sender<Tune> tune;
    private final Sender<Look> looks;
    private final Sender<Clock> clock;
    private final Sender<Step> step;
    private final Sender<Showing> showing;
    private final Controls controls;
    private final Metrics metrics = new Metrics();
    private final Orbit orbit = new Orbit();
    private final Node canvas;
    private final OrbitControl orbitControl;
    private final Readout readout;
    private final Sidebar sidebar;
    private final Dock dock;

    private TechniqueView flatView;
    private Node flatPane;
    private TechniqueView surfaceView;
    private Node surfacePane;
    /** The pane the picture shows now. */
    private Node canvasShows;

    // What was last told to physics, so a change is told once.
    private double speed = -1;
    private boolean paused;
    private Scenario tunedFor;
    private Scenario.Tuning tuned;
    private Pace paced;
    private Look looked;
    private Report report = Report.waiting(null);

    private dev.vexelray.sim.fluid.gui.View shown = dev.vexelray.sim.fluid.gui.View.DEPTH;
    private dev.vexelray.sim.fluid.gui.View fadingFrom = dev.vexelray.sim.fluid.gui.View.DEPTH;
    private long viewFadeStart = Long.MIN_VALUE;

    Screen(Gui gui, Keymap keys, TitleBar titleBar, Settings settings, Timer timer, Sender<Start> start,
           Sender<Tune> tune, Sender<Look> looks, Sender<Clock> clock, Sender<Step> step, Sender<Showing> showing,
           Sender<Press> press) {
        this.gui = gui;
        this.start = start;
        this.tune = tune;
        this.looks = looks;
        this.clock = clock;
        this.step = step;
        this.showing = showing;
        // From the defaults every launch: a setting given at launch is a property by now (Controls.asProperties); what
        // an older build left in the settings file goes first, so it cannot be read as one.
        Controls.forget(settings);
        this.controls = new Controls(System::getProperty);

        canvas = gui.column()
                .width(Length.grow(1f)).height(Length.FILL)
                .corner(dev.vexelray.sim.fluid.demo.Look.CORNER)
                .clip(true)
                .background(gui.theme().color(Role.WELL));
        gui.landmark("view", canvas);
        // Dragging in the picture turns the camera, which does nothing while the flat picture is what is shown.
        orbitControl = new OrbitControl(gui, canvas, orbit);
        orbitControl.active(false);
        readout = new Readout(gui);
        sidebar = new Sidebar(gui, controls);
        dock = new Dock(gui, controls, metrics, readout);

        Node body = gui.row()
                .width(Length.FILL).height(Length.grow(1f))
                .gap(dev.vexelray.sim.fluid.demo.Look.GAP).padding(dev.vexelray.sim.fluid.demo.Look.WIDE, dev.vexelray.sim.fluid.demo.Look.WIDE)
                .alignItems(AlignItems.STRETCH)
                .children(sidebar.node(), canvas, dock.node());
        gui.root().direction(Direction.COLUMN)
                .background(gui.theme().color(Role.PAGE))
                .children(titleBar.node(), body);
        keys(keys, press);
        timer.every(BEAT, Messages.BEAT_TOPIC, new Beat());
    }

    /** Every control is one key, and every key only records a request; see {@link Controls}. */
    private static void keys(Keymap keys, Sender<Press> press) {
        Key[] digits = {Key.DIGIT_1, Key.DIGIT_2, Key.DIGIT_3, Key.DIGIT_4, Key.DIGIT_5, Key.DIGIT_6, Key.DIGIT_7,
                Key.DIGIT_8};
        dev.vexelray.sim.fluid.gui.View[] views = dev.vexelray.sim.fluid.gui.View.values();
        for (int k = 0; k < views.length && k < digits.length; k++) {
            keys.action("fluid.view." + views[k].name().toLowerCase(java.util.Locale.ROOT),
                    "Colour by " + views[k].label(), Shortcut.of(digits[k])).sends(press, new Press(Act.SHOW, views[k]));
        }
        keys.action("fluid.next", "The next scenario", Shortcut.of(Key.N)).sends(press, new Press(Act.NEXT_SCENARIO));
        keys.action("fluid.reset", "Start the scenario again", Shortcut.of(Key.R)).sends(press, new Press(Act.RESET));
        keys.action("fluid.pause", "Pause, or run on", Shortcut.of(Key.SPACE)).sends(press, new Press(Act.PAUSE));
        keys.action("fluid.step", "One step", Shortcut.of(Key.PERIOD)).sends(press, new Press(Act.STEP));
        keys.action("fluid.stability", "A safe step, or too big", Shortcut.of(Key.C))
                .sends(press, new Press(Act.STABILITY));
        keys.action("fluid.slice", "The middle slice, or all through", Shortcut.of(Key.V))
                .sends(press, new Press(Act.SLICE));
        keys.action("fluid.volume", "The surface, or a flat picture", Shortcut.of(Key.D))
                .sends(press, new Press(Act.VOLUME));
        keys.action("fluid.faster", "Faster", Shortcut.of(Key.EQUAL)).sends(press, new Press(Act.FASTER));
        keys.action("fluid.slower", "Slower", Shortcut.of(Key.MINUS)).sends(press, new Press(Act.SLOWER));
    }

    /** A key. */
    @Subscribe
    public void press(Press p) {
        switch (p.act()) {
            case SHOW -> controls.show(p.view());
            case NEXT_SCENARIO -> controls.nextScenario();
            case RESET -> controls.reset();
            case PAUSE -> controls.togglePause();
            case STEP -> controls.step();
            case STABILITY -> controls.toggleStability();
            case SLICE -> controls.toggleSlice();
            case VOLUME -> controls.toggleVolume();
            case FASTER -> controls.faster();
            case SLOWER -> controls.slower();
        }
        beat(new Beat());
    }

    /** A button: the scenario list's, the transport's or the panel's. */
    @Subscribe
    public void pressed(Button.Pressed b) {
        if (sidebar.pressed(b.button()) || dock.pressed(b.button())) {
            beat(new Beat());
        }
    }

    /** The panel brought up to date, and what it asks for told to physics. */
    @Subscribe
    public void beat(Beat b) {
        sidebar.sync();
        dock.sync();
        settle();
        readings();
    }

    /** The readings, as the physics lane last measured them. */
    @Subscribe
    public void report(Report r) {
        report = r;
        metrics.take(r.figures());
        metrics.keepingUp = r.keepingUp();
        metrics.stepEveryMs = r.stepEveryMs();
        if (r.scales() != null && !r.scales().equals(scene.scales())) {
            scene = new Scene(scene.flat(), scene.from(), scene.to(), scene.fadeStart(), r.scales());
        }
        picture();
    }

    /** A new feed: a technique and a view of their own, shown in place of the last of its kind. */
    @Subscribe
    public void shown(Shown s) {
        TechniqueView.Params params = new TechniqueView.Params();
        TechniqueView view;
        if (s.kind() == Kind.SURFACE) {
            SurfaceTechnique march = new SurfaceTechnique(
                    new SurfaceTechnique.Grid(s.nx(), s.ny(), s.nz(), s.restMass(), s.light()), orbit);
            Surface.Rgb sky = SurfaceTechnique.sky();
            view = TechniqueView.of(params, march).bind(march, SurfaceTechnique.GRID, s.feed())
                    .clear((float) sky.r(), (float) sky.g(), (float) sky.b(), 1f);
            if (surfaceView != null) {
                surfaceView.close();
            }
            surfaceView = view;
            surfacePane = new TechniquePane(gui, view).node();
        } else {
            FieldTechnique field = new FieldTechnique(s.nx(), s.ny(), params);
            view = TechniqueView.of(params, field).bind(field, FieldTechnique.FIELD, s.feed());
            if (flatView != null) {
                flatView.close();
            }
            flatView = view;
            flatPane = new TechniquePane(gui, view).node();
            scene = new Scene(view, scene.from(), scene.to(), scene.fadeStart(), scene.scales());
        }
        picture();
        showing.send(new Showing(s.kind(), s.id()));
    }

    /** The pane wanted, in the picture: the surface's, while it is wanted and there is one, else the flat picture's. */
    private void picture() {
        boolean surface = surfaceWanted() && surfacePane != null;
        Node pane = surface ? surfacePane : flatPane;
        if (pane == null) {
            return;
        }
        if (canvasShows != pane) {
            canvas.arrange(pane);
            canvasShows = pane;
            orbitControl.active(surface);
        }
    }

    /** Whether the three-dimensional water is to be drawn as a surface: asked for, and its simulation can be. */
    private boolean surfaceWanted() {
        return report.scenario() != null && report.scenario().dimensions() == 3 && controls.volume()
                && report.figures().surface();
    }

    /** What the controls ask for, against what was last said: physics sent what changed. */
    private void settle() {
        long now = System.nanoTime();
        double wantedSpeed = controls.timeScale();
        boolean wantedPause = controls.paused();
        if (wantedSpeed != speed || wantedPause != paused) {
            speed = wantedSpeed;
            paused = wantedPause;
            clock.send(new Clock(speed, paused));
        }
        Pace pace = new Pace(controls.courant(), controls.stepScale(), (int) controls.particles());
        if (controls.takeReset()) {
            Scenario next = controls.scenario();
            Scenario.Tuning tuning = controls.tuning(next);
            start.send(new Start(next, tuning, pace));
            tunedFor = next;
            tuned = tuning;
            paced = pace;
        }
        // What the running scenario takes without starting again: its own knobs, not the selected scenario's, which
        // differs while the selected one's start is being made.
        Scenario running = report.scenario();
        if (running != null) {
            Scenario.Tuning tuning = controls.tuning(running);
            if (running != tunedFor || !tuning.equals(tuned) || !pace.equals(paced)) {
                tune.send(new Tune(running, tuning, pace));
                tunedFor = running;
                tuned = tuning;
                paced = pace;
            }
            dev.vexelray.sim.fluid.gui.View wanted = controls.view(running);
            if (wanted != shown) {
                // Whichever view dominates the picture now is the one the new fade starts from.
                fadingFrom = progress(now, viewFadeStart, VIEW_FADE_NANOS) >= 0.5 ? shown : fadingFrom;
                shown = wanted;
                viewFadeStart = now;
                scene = new Scene(scene.flat(), fadingFrom.ordinal(), shown.ordinal(), now, scene.scales());
            }
        }
        boolean fading = progress(now, viewFadeStart, VIEW_FADE_NANOS) < 1;
        Look look = new Look(shown, fading ? fadingFrom : shown, controls.slice(), surfaceWanted());
        if (!look.equals(looked)) {
            looks.send(look);
            looked = look;
        }
        if (controls.takeStep()) {
            step.send(new Step());
        }
        picture();
    }

    /** The readout's lines and the panel's numbers: the physics lane's, and the window's own. */
    private void readings() {
        Scenario running = report.scenario();
        if (running == null) {
            // The first start is still being made: nothing to draw yet, and the window is not held up for it.
            readout.set(Line.SCENARIO, "scenario  starting " + controls.scenario().title());
            return;
        }
        Scenario starting = report.starting();
        String making = starting == null ? "" : starting == running ? " · restarting" : " · starting " + starting.title();
        readout.set(Line.SCENARIO, "scenario  " + running.title() + making);
        // The formula appears only once the fade has finished, so a script can wait for a view to be on screen.
        boolean fading = progress(System.nanoTime(), viewFadeStart, VIEW_FADE_NANOS) < 1;
        readout.set(Line.VIEW, fading
                ? String.format("view      %s -> %s", fadingFrom.label(), shown.label())
                : String.format("view      %-10s %s", shown.label(), shown.quantity()));
        readout.heading(report.heading());
        report.lines().each(readout::set);
        readout.set(Line.TIME, String.format("time      %8.3f s  x%-6s %s · world at %.0f%% · a step every %.1f ms",
                metrics.simTime, trim(controls.timeScale()), controls.paused() ? "paused" : "running",
                100 * metrics.keepingUp, metrics.stepEveryMs));
    }

    /**
     * The asked half, every frame the window draws: the flat picture's colouring blended from one view to the next over
     * a few frames, and the scales its colours span. It asks for frames only while a fade runs: a step landing in a feed
     * wakes the window itself, and so does a turn of the camera, which is input.
     */
    @Draw
    public static long draw(Scene s, Frame frame, Drawn out) {
        if (s.flat() == null) {
            return Frame.NEVER;
        }
        double t = progress(frame.monoNanos(), s.fadeStart(), VIEW_FADE_NANOS);
        out.param(s.flat(), FieldTechnique.FROM, s.from());
        out.param(s.flat(), FieldTechnique.TO, s.to());
        out.param(s.flat(), FieldTechnique.BLEND, (float) (t * t * (3 - 2 * t)));
        if (s.scales() != null) {
            for (int i = 0; i < 7; i++) {
                out.param(s.flat(), FieldTechnique.SCALES + i, FieldTechnique.scales(s.scales(), i));
            }
        }
        return t < 1 ? frame.presentNanos() : Frame.NEVER;
    }

    /** The views and the orbit's input; the feeds are the physics lane's to close. */
    @Override
    public void close() {
        if (flatView != null) {
            flatView.close();
        }
        if (surfaceView != null) {
            surfaceView.close();
        }
        orbitControl.close();
    }

    private static String trim(double value) {
        return value >= 1 ? String.format("%.0f", value) : String.format("1/%.0f", 1 / value);
    }

    private static double progress(long now, long start, long duration) {
        if (start == Long.MIN_VALUE) {
            return 1;
        }
        return Math.min(1, Math.max(0, (now - start) / (double) duration));
    }
}
