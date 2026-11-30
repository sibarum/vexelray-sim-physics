package dev.vexelray.sim.physics.demo;

import dev.vexelray.framework.api.Subscribe;
import dev.vexelray.framework.api.View;
import dev.vexelray.framework.core.WindowOpened;
import dev.vexelray.gui.core.Gui;
import dev.vexelray.gui.core.Node;
import dev.vexelray.gui.core.TechniqueView;
import dev.vexelray.gui.core.input.Hold;
import dev.vexelray.gui.core.input.Shortcut;
import dev.vexelray.gui.core.input.Trigger;
import dev.vexelray.gui.core.layout.LayoutEnums.AlignItems;
import dev.vexelray.gui.core.layout.LayoutEnums.Direction;
import dev.vexelray.gui.core.layout.Length;
import dev.vexelray.gui.core.style.Role;
import dev.vexelray.gui.icons.Icon;
import dev.vexelray.gui.keymap.Keymap;
import dev.vexelray.gui.widget.Button;
import dev.vexelray.gui.widget.Inspector;
import dev.vexelray.gui.widget.TechniquePane;
import dev.vexelray.gui.widget.TitleBar;
import dev.vexelray.sim.core.gui.DemoLook;
import dev.vexelray.sim.core.gui.Orbit;
import dev.vexelray.sim.core.gui.OrbitControl;
import dev.vexelray.sim.core.gui.Pick;
import dev.vexelray.sim.fluid.gui.BubbleTechnique;
import dev.vexelray.sim.fluid.gui.SprayTechnique;
import dev.vexelray.sim.fluid.gui.SurfaceTechnique;
import dev.vexelray.sim.physics.demo.Messages.Act;
import dev.vexelray.sim.physics.demo.Messages.Air;
import dev.vexelray.sim.physics.demo.Messages.Clock;
import dev.vexelray.sim.physics.demo.Messages.Hull;
import dev.vexelray.sim.physics.demo.Messages.Kick;
import dev.vexelray.sim.physics.demo.Messages.Light;
import dev.vexelray.sim.physics.demo.Messages.Press;
import dev.vexelray.sim.physics.demo.Messages.Push;
import dev.vexelray.sim.physics.demo.Messages.Report;
import dev.vexelray.sim.physics.demo.Messages.Showing;
import dev.vexelray.sim.physics.demo.Messages.Shown;
import dev.vexelray.sim.physics.demo.Messages.Start;
import dev.vexelray.sim.rigid.gui.RigidTechnique;
import dev.vexelray.sim.rigid.gui.Shape;
import dev.vexelray.surface.Surface;
import sibarum.atchung.Sender;
import sibarum.tactroller.api.Key;

import java.util.EnumMap;
import java.util.List;
import java.util.Map;

/**
 * The window: the box in the water on the left, and on the right a remote ({@link Remote}: the shoves, pause and let
 * go again, each saying its key), the box's and the water's settings and the readings. A
 * {@code @View}, so it runs on the GUI thread, and tells {@link Physics} what is asked as messages.
 *
 * <h2>One picture of two simulations</h2>
 *
 * The box's technique ({@link RigidTechnique}: the sky, the floor and the box, traced) and the water's
 * ({@link SurfaceTechnique}: its surface, marched) draw into one {@link TechniqueView} with a depth buffer, through the
 * same lens and the same camera, each writing its own depth in the march's convention. So the water hides what is under
 * it, and the box shows above it, per pixel. The host draws it, from the two feeds the physics lane keeps; nothing
 * waits for physics.
 */
@View
final class Screen implements AutoCloseable {

    /** The densities offered, as a share of the water's. */
    static final List<Double> DENSITIES = List.of(0.25, 0.5, 0.75, 0.9, 1.5);
    /** How far above the water the box's lowest corner is let go, in metres. */
    static final List<Double> DROPS = List.of(0.0, 0.06, 0.2, 0.35);
    /** How far the box is turned when let go, in degrees. */
    static final List<Double> TILTS = List.of(0.0, 10.0, 30.0, 45.0);
    /**
     * The shoves, each a hold, by a button and a key alike: a kick when it begins, so a tap still shoves, then a steady
     * push for as long as it is held. The kick in metres a second (radians a second for a spin), the push in metres a
     * second squared (radians a second squared). Sized 2026-11-29, once the water let go of the box (the band in
     * {@code Flip3.solidNode}), on the slab floating, held 0.4 s: the toss lifts it clear, to about 66 cm, its push just
     * over gravity, so a box held up in the air climbs slowly rather than flying off; a push carries it about 20 cm
     * without striking the wall; the dunk takes it most of the way to the floor. A tapped toss bobs it 3.5 cm, a tapped
     * dunk only a centimetre, as the water takes a flat face's blow. The flip still clears the water far enough to land
     * turned over, and a twirl turns a plank about 100° over a second and a half.
     */
    enum Shove {
        DUNK("Dunk", Icon.ARROW_DOWN, "Push the box under", Key.DOWN, new Kick(0, -1.0, 0, 0, 0, 0), new Push(0, -20, 0, 0, 0, 0)),
        TOSS("Toss", Icon.ARROW_UP, "Lift the box up", Key.UP, new Kick(0, 0.8, 0, 0, 0, 0), new Push(0, 10, 0, 0, 0, 0)),
        LEFT("Push", Icon.ARROW_LEFT, "Push the box left", Key.LEFT, new Kick(-0.4, 0, 0, 0, 0, 0), new Push(-4, 0, 0, 0, 0, 0)),
        RIGHT("Push", Icon.ARROW_RIGHT, "Push the box right", Key.RIGHT, new Kick(0.4, 0, 0, 0, 0, 0), new Push(4, 0, 0, 0, 0, 0)),
        TWIRL("Twirl", Icon.ROTATE_CW, "Spin the box about its up", Key.T, new Kick(0, 0, 0, 0, 5, 0), new Push(0, 0, 0, 0, 40, 0)),
        FLIP("Flip", Icon.ROTATE, "Lift the box, turning it over", Key.F, new Kick(0, 1.0, 0, 8, 0, 0),
                new Push(0, 14, 0, 40, 0, 0));

        final String label;
        final Icon icon;
        final String says;
        final Key key;
        final Kick kick;
        final Push push;

        Shove(String label, Icon icon, String says, Key key, Kick kick, Push push) {
            this.label = label;
            this.icon = icon;
            this.says = says;
            this.key = key;
            this.kick = kick;
            this.push = push;
        }

        /** The keymap action, and the hold's name in the window's tree: {@code physics.dunk}. */
        String id() {
            return "physics." + name().toLowerCase(java.util.Locale.ROOT);
        }
    }
    /**
     * How hard the shoves are, as times their own: the kick a hold begins with and the push while it is held alike, so a
     * harder one is both more sudden and more powerful. Chosen while the box runs, it does not let the box go again.
     */
    static final List<Double> STRENGTHS = List.of(1.0, 2.0, 4.0, 8.0);
    /** How far the floor's light is bent apart by colour, as times water's own. */
    static final List<Double> DISPERSIONS = List.of(1.0, 10.0, 20.0, 40.0);
    /** The water's nodes along each side offered: its particles go as the cube of it, and the step's cost with them. */
    static final List<Integer> NODES = List.of(32, 40, 48, 56, 64);
    /** How much of its pull a stretched particle keeps: 1 holds the water together like a strong surface tension. */
    static final List<Double> COHESIONS = List.of(1.0, 0.3, 0.1, 0.0);
    private static final double WATER = 1000;

    enum Line { TIME, HEIGHT, FORCE, SPEED, COST, PROBLEM, KEYS }

    private final Gui gui;
    private final Sender<Start> start;
    private final Sender<Clock> clock;
    private final Sender<Light> light;
    private final Sender<Kick> kick;
    private final Sender<Showing> showing;
    private final Sender<Inspector.Values> told;
    private final Orbit orbit = new Orbit();
    private final Node canvas;
    private final OrbitControl orbitControl;
    private final Inspector settings;
    private final Button reset;
    private final Button pause;
    /** The pause key's icon and word, which say what a press will do. */
    private final Remote.Face pauseFace;
    private final Sender<Push> pushing;
    private final Sender<Air> airing;
    /** The air hold's address in this tree. */
    private final String airAddress;
    /** Each shove's hold address in this tree, and how many of its holds have begun, as last heard. */
    private final Map<String, Shove> holds = new java.util.HashMap<>();
    private final Map<Shove, Long> starts = new EnumMap<>(Shove.class);
    private final java.util.EnumSet<Shove> held = java.util.EnumSet.noneOf(Shove.class);
    private final Map<Line, Node> lines = new EnumMap<>(Line.class);
    private TechniqueView view;
    private double density = 0.5;
    private Hull hull = Physics.HULL;
    private double drop = 0.2;
    private double tilt = 0;
    private int nodes = Physics.NODES;
    private double cohesion = Physics.COHESION;
    private double dispersion = Physics.DISPERSION;
    private double strength = 1;
    private boolean paused;

    Screen(Gui gui, Keymap keys, TitleBar titleBar, Sender<Start> start, Sender<Clock> clock,
           Sender<Light> light, Sender<Kick> kick, Sender<Push> pushing, Sender<Air> airing,
           Sender<Showing> showing,
           Sender<Inspector.Values> told, Sender<Press> press) {
        this.gui = gui;
        this.start = start;
        this.clock = clock;
        this.light = light;
        this.kick = kick;
        this.pushing = pushing;
        this.airing = airing;
        this.showing = showing;
        this.told = told;
        RigidTechnique.prepare(Shape.BOXES);

        canvas = gui.column()
                .width(Length.grow(1f)).height(Length.FILL)
                .corner(DemoLook.CORNER)
                .clip(true)
                .background(gui.theme().color(Role.WELL));
        gui.landmark("view", canvas);
        orbitControl = new OrbitControl(gui, canvas, orbit);

        // The keys first, so each button can say the chord its action is bound to.
        keys.action("physics.pause", "Pause, or run on", Shortcut.of(Key.SPACE)).sends(press, new Press(Act.PAUSE));
        keys.action("physics.reset", "Let the box go again", Shortcut.of(Key.R)).sends(press, new Press(Act.RESET));

        // The remote: the transport's two in the middle and a bottom corner, the shoves round them.
        reset = new Button(gui, "Let go again").name("transport.reset");
        pause = new Button(gui, "Pause").name("transport.pause").kind(Button.Kind.PRIMARY);
        gui.landmark("transport.reset", reset.node());
        gui.landmark("transport.pause", pause.node());
        Remote.key(gui, reset, Icon.RESET, "Let go", chords(keys, "physics.reset"), Role.INK, Role.DIM);
        pauseFace = Remote.key(gui, pause, Icon.PAUSE, "Pause", chords(keys, "physics.pause"), Role.ON_ACTION,
                Role.ON_ACTION);
        Map<Shove, Node> shoveKeys = new EnumMap<>(Shove.class);
        // Each shove is one hold with two holders, its key and its button: either holds it, and the button lights
        // while the key does.
        for (Shove s : Shove.values()) {
            Hold.Ref hold = keys.hold(s.id(), s.says, Shortcut.of(s.key));
            Button b = new Button(gui, s.label).holds(hold);
            Remote.key(gui, b, s.icon, s.label, chords(keys, s.id()), Role.INK, Role.DIM);
            gui.landmark("shove." + s.name().toLowerCase(java.util.Locale.ROOT), b.node());
            holds.put(gui.address(s.id()), s);
            starts.put(s, 0L);
            shoveKeys.put(s, b.node());
        }
        // And air from the floor under the box, while held: bubbles rising into it, out along its underside, and up.
        Hold.Ref air = keys.hold("physics.air", "Let air out of the floor under the box", Shortcut.of(Key.B));
        Button airButton = new Button(gui, "Air").holds(air);
        Remote.key(gui, airButton, Icon.WAVE_SINE, "Air", chords(keys, "physics.air"), Role.INK, Role.DIM);
        gui.landmark("shove.air", airButton.node());
        airAddress = gui.address("physics.air");
        Node remote = Remote.pad(gui,
                shoveKeys.get(Shove.TWIRL), shoveKeys.get(Shove.TOSS), shoveKeys.get(Shove.FLIP),
                shoveKeys.get(Shove.LEFT), Remote.middle(gui, pause), shoveKeys.get(Shove.RIGHT),
                airButton.node(), shoveKeys.get(Shove.DUNK), reset.node());
        settings = new Inspector(gui).name("settings")
                .add(new Pick<>("hull", "Box", "Shape", List.of(Hull.values()), h -> h.label))
                .add(new Pick<>("density", "Box", "Density", DENSITIES,
                        d -> d < 1 ? String.format("%.2f of water", d) : String.format("%.1f × water: sinks", d)))
                .add(new Pick<>("drop", "Box", "Let go", DROPS,
                        d -> d == 0 ? "touching the water" : String.format("%.0f cm above it", 100 * d)))
                .add(new Pick<>("tilt", "Box", "Turned", TILTS,
                        d -> d == 0 ? "level" : String.format("%.0f°", d)))
                .add(new Pick<>("strength", "Box", "Shoves", STRENGTHS,
                        s -> s == 1 ? "as they are" : String.format("%.0f × as hard", s)))
                .add(new Pick<>("nodes", "Water", "Particles", NODES,
                        k -> String.format("%,d k", Physics.particles(k) / 1000)))
                .add(new Pick<>("cohesion", "Water", "Holds together", COHESIONS,
                        c -> c == 1 ? "fully" : c == 0 ? "not at all" : String.format("%.0f%%", 100 * c)))
                .add(new Pick<>("dispersion", "Light", "Colours parted", DISPERSIONS,
                        d -> d == 1 ? "water's own" : String.format("%.0f × water's", d)));

        Node about = gui.text("A box let go above still water. The water and the box are two simulations that do not know "
                        + "each other; every two milliseconds the box tells the water where it is, and the water tells the box "
                        + "what it did to it. Floating level, it settles where Archimedes says: under by its density's share "
                        + "of its height. Shove it and watch the water push back.")
                .width(Length.grow(1f)).font(DemoLook.UI).textSize(DemoLook.LABEL).textColor(gui.theme().color(Role.DIM));
        // The remote beside what it is for, so the two old rows of buttons and the paragraph share one band.
        Node remoteAndAbout = gui.row().width(Length.FILL).gap(DemoLook.WIDE).alignItems(AlignItems.CENTER)
                .children(remote, about);
        Node[] readings = new Node[Line.values().length];
        for (Line line : Line.values()) {
            Node node = gui.text(" ").width(Length.FILL)
                    .font(line == Line.KEYS ? DemoLook.UI : DemoLook.MONO)
                    .textSize(line == Line.KEYS ? DemoLook.SMALL : DemoLook.LABEL)
                    .textColor(gui.theme().color(line == Line.PROBLEM ? Role.DANGER
                            : line == Line.KEYS ? Role.DIM : Role.INK));
            gui.landmark("reading." + line.name().toLowerCase(java.util.Locale.ROOT), node);
            lines.put(line, node);
            readings[line.ordinal()] = node;
        }
        lines.get(Line.KEYS).text("Hold a key, or its button, to keep pushing · drag to turn · wheel to zoom");
        Node heading = gui.text("Readings").font(DemoLook.UI).textSize(DemoLook.HEADING)
                .textColor(gui.theme().color(Role.INK));
        Node panel = gui.column().direction(Direction.COLUMN)
                .width(Length.rem(26)).height(Length.FILL)
                .gap(DemoLook.GAP).padding(DemoLook.WIDE, DemoLook.WIDE)
                .background(gui.theme().color(Role.PANEL))
                .children(remoteAndAbout, settings.node(), heading,
                        gui.column().direction(Direction.COLUMN).width(Length.FILL).gap(DemoLook.TIGHT)
                                .children(readings));

        Node body = gui.row()
                .width(Length.FILL).height(Length.grow(1f))
                .gap(DemoLook.GAP).padding(DemoLook.WIDE, DemoLook.WIDE)
                .alignItems(AlignItems.STRETCH)
                .children(canvas, panel);
        gui.root().direction(Direction.COLUMN)
                .background(gui.theme().color(Role.PAGE))
                .children(titleBar.node(), body);
    }

    /** What the action {@code id} is bound to now, for its button to say. */
    private static List<Trigger> chords(Keymap keys, String id) {
        return keys.action(id).map(keys::chords).orElse(List.of());
    }

    /** The window is up, and the physics lane with it: the first start. */
    @Subscribe
    public void opened(WindowOpened m) {
        told.send(new Inspector.Values(settings.address(), Map.of("hull", hull, "density", density, "drop", drop,
                "tilt", tilt, "strength", strength, "nodes", nodes, "cohesion", cohesion, "dispersion", dispersion)));
        clock.send(new Clock(false));
        letGo();
    }

    private void letGo() {
        start.send(new Start(density * WATER, hull, drop, tilt, nodes, cohesion));
    }

    /** A key. */
    @Subscribe
    public void press(Press p) {
        switch (p.act()) {
            case PAUSE -> {
                paused = !paused;
                pause.label(paused ? "Resume" : "Pause");
                pauseFace.word().text(paused ? "Resume" : "Pause");
                pauseFace.icon().icon(paused ? Icon.PLAY : Icon.PAUSE);
                clock.send(new Clock(paused));
            }
            case RESET -> letGo();
        }
    }

    /** The transport's buttons. */
    @Subscribe
    public void pressed(Button.Pressed b) {
        if (b.button().equals(reset.address())) {
            press(new Press(Act.RESET));
        } else if (b.button().equals(pause.address())) {
            press(new Press(Act.PAUSE));
        }
    }

    /**
     * A shove's hold moved: a kick for each hold begun since it was last heard (so a tap inside a frame, which never
     * shows down, still shoves), and the held shoves, summed, told to the physics lane as the push it keeps applying.
     */
    @Subscribe
    public void held(Hold h) {
        if (h.address().equals(airAddress)) {
            airing.send(new Air(h.down()));
            return;
        }
        Shove s = holds.get(h.address());
        if (s == null) {
            return;
        }
        long begun = Math.min(h.starts() - starts.get(s), 3);
        starts.put(s, h.starts());
        Kick k0 = s.kick;
        Kick hard = new Kick(strength * k0.du(), strength * k0.dv(), strength * k0.dw(),
                strength * k0.dox(), strength * k0.doy(), strength * k0.doz());
        for (long k = 0; k < begun; k++) {
            kick.send(hard);
        }
        if (h.down() ? held.add(s) : held.remove(s)) {
            sendPush();
        }
    }

    /** The held shoves, summed and made as hard as chosen, told to the physics lane as the push it keeps applying. */
    private void sendPush() {
        double[] a = new double[6];
        for (Shove on : held) {
            Push p = on.push;
            double[] each = {p.au(), p.av(), p.aw(), p.aox(), p.aoy(), p.aoz()};
            for (int i = 0; i < 6; i++) {
                a[i] += strength * each[i];
            }
        }
        pushing.send(new Push(a[0], a[1], a[2], a[3], a[4], a[5]));
    }

    /**
     * The box's shape, density, height or turn, chosen: the box let go again with it. Or how far the floor's light is
     * parted by colour.
     */
    @Subscribe
    public void edited(Inspector.Edited e) {
        if (!e.inspector().equals(settings.address())) {
            return;
        }
        switch (e.property()) {
            case "hull" -> hull = (Hull) e.value();
            case "density" -> density = (Double) e.value();
            case "drop" -> drop = (Double) e.value();
            case "tilt" -> tilt = (Double) e.value();
            case "nodes" -> nodes = (Integer) e.value();
            case "cohesion" -> cohesion = (Double) e.value();
            case "strength" -> {
                strength = (Double) e.value();
                if (!held.isEmpty()) {
                    sendPush();
                }
                return;
            }
            case "dispersion" -> {
                dispersion = (Double) e.value();
                light.send(new Light(dispersion));
                return;
            }
            default -> {
                return;
            }
        }
        letGo();
    }

    /**
     * The feeds, once: the box's technique and the water's in one view with a depth buffer, through one lens, the box's
     * writing its depth in the march's convention.
     */
    @Subscribe
    public void shown(Shown s) {
        TechniqueView.Params params = new TechniqueView.Params();
        double[] extent = {s.width(), s.width(), s.width()};
        RigidTechnique box = new RigidTechnique(Shape.BOXES, 1, extent, orbit, params);
        // The water's reflected and refracted rays trace the box's picture, read from the box's feed as that picture
        // reads it, and are lit by its light.
        double[] light = RigidTechnique.light();
        SurfaceTechnique.Surroundings around = new SurfaceTechnique.Surroundings(
                RigidTechnique.surroundings(Shape.BOXES, "boxes", SurfaceTechnique.SURROUNDINGS_BINDING, 1, extent),
                light[0], light[1], light[2], RigidTechnique.ambient());
        SurfaceTechnique.Grid grid = new SurfaceTechnique.Grid(s.nodes(), s.nodes(), s.nodes(), 1, s.light(), s.bubbles(),
                s.spray());
        SurfaceTechnique water = new SurfaceTechnique(grid, orbit, RigidTechnique.FOCAL_LENGTH, around);
        box.depth(water.depthNear(), water.depthFar());
        // The air the water traps, as bubbles rising through it and floating on it, through the same lens and depth.
        BubbleTechnique bubbles = new BubbleTechnique(grid, orbit, RigidTechnique.FOCAL_LENGTH, water.depthNear(),
                water.depthFar(), light);
        Surface.Rgb sky = SurfaceTechnique.sky();
        TechniqueView made;
        if (s.spray() > 0) {
            // The water thrown clear, as its drops, likewise.
            SprayTechnique spray = new SprayTechnique(grid, orbit, RigidTechnique.FOCAL_LENGTH, water.depthNear(),
                    water.depthFar(), light);
            made = TechniqueView.of(params, box, water, bubbles, spray).bind(spray, SprayTechnique.GRID, s.water());
        } else {
            made = TechniqueView.of(params, box, water, bubbles);
        }
        made = made
                .bind(box, RigidTechnique.SHOWN, s.box())
                .bind(water, SurfaceTechnique.GRID, s.water())
                .bind(water, SurfaceTechnique.SURROUNDINGS, s.box())
                .bind(bubbles, BubbleTechnique.GRID, s.water())
                .depth(true)
                .clear((float) sky.r(), (float) sky.g(), (float) sky.b(), 1f);
        canvas.arrange(new TechniquePane(gui, made).node());
        if (view != null) {
            view.close();
        }
        view = made;
        showing.send(new Showing(s.id()));                          // the water's feeds before this one may go
    }

    /** The readings. */
    @Subscribe
    public void report(Report r) {
        lines.get(Line.TIME).text(String.format("%.2f s · %d exchanges a step · world at %.0f%%%s", r.time(),
                r.exchanges(), 100 * r.keepingUp(), paused ? " · paused" : ""));
        lines.get(Line.HEIGHT).text(String.format("Box at %.1f cm · Archimedes says %.1f cm (%+.1f mm)",
                100 * r.height(), 100 * r.expected(), 1000 * (r.height() - r.expected())));
        lines.get(Line.FORCE).text(String.format("Water lifts %.1f N · it weighs %.1f N", r.lift(), r.weight()));
        lines.get(Line.SPEED).text(String.format("Moving %+.3f m/s · tilted %.0f° · density %.0f kg/m³", r.speed(),
                r.tilt(), r.density()));
        lines.get(Line.COST).text(String.format("A world step %.1f ms of a 16.7 ms budget", r.stepMs()));
        lines.get(Line.PROBLEM).text(r.problem().isEmpty() ? " " : r.problem());
    }

    /** The view and the orbit's input; the feeds are the physics lane's to close. */
    @Override
    public void close() {
        if (view != null) {
            view.close();
        }
        orbitControl.close();
        settings.close();
    }
}
