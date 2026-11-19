package dev.vexelray.sim.fluid.demo;

import dev.vexelray.gui.core.Feed;
import dev.vexelray.sim.fluid.gui.Scales;
import dev.vexelray.sim.fluid.gui.View;
import sibarum.atchung.Topic;

import java.util.Map;

import static dev.vexelray.sim.fluid.demo.Readout.Line;

/**
 * What {@link Screen} and {@link Physics} tell each other: the topics, declared once, and what each carries. Every
 * payload is a record of values, so it crosses between the GUI thread and the physics lane as if it had crossed a wire;
 * the one handle among them is a {@link Feed}, which is made to be shared.
 */
final class Messages {

    private Messages() {
    }

    /**
     * Start {@code scenario} again from its first step, with these knobs: a new simulation if the running one cannot
     * hold it, made on the physics lane. A sample: only the newest start is worth making.
     */
    static final Topic<Start> START_TOPIC = Topic.state(Start.class);

    record Start(Scenario scenario, Scenario.Tuning tuning, Pace pace) {
    }

    /**
     * The knobs that change the running scenario without starting it again, and how it is paced, from the next step on;
     * ignored by any other scenario. A sample: only the newest matters.
     */
    static final Topic<Tune> TUNE_TOPIC = Topic.state(Tune.class);

    record Tune(Scenario scenario, Scenario.Tuning tuning, Pace pace) {
    }

    /**
     * How the step is sized, and how the three-dimensional water is thinned.
     *
     * @param courant   the acoustic Courant number the step is sized for
     * @param stepScale how much of that step a three-dimensional scenario takes
     * @param particles particles a cell three-dimensional water is held to: eight, four, two or one
     */
    record Pace(double courant, double stepScale, int particles) {
    }

    /** What the picture needs from a step, so nothing else is read back for it. A sample. */
    static final Topic<Look> LOOK_TOPIC = Topic.state(Look.class);

    /**
     * What the picture needs.
     *
     * @param shown   the view on screen
     * @param fading  the view a fade is from
     * @param slice   a three-dimensional flat picture is the middle layer, not the depth integrated
     * @param surface the three-dimensional water is drawn as a surface from its feed, so no flat picture is made
     */
    record Look(View shown, View fading, boolean slice, boolean surface) {
    }

    /** How fast the world runs against the wall's time, and whether it is held. A sample. */
    static final Topic<Clock> CLOCK_TOPIC = Topic.state(Clock.class);

    record Clock(double speed, boolean paused) {
    }

    /** One step, while the world is held. An edge. */
    static final Topic<Step> STEP_TOPIC = Topic.edge(Step.class);

    record Step() {
    }

    /** Run the next step, if one is due: the physics lane's to itself, by its timer. A sample. */
    static final Topic<Next> NEXT_TOPIC = Topic.state(Next.class);

    record Next() {
    }

    /** What a feed holds: the three-dimensional water's grid for its surface, or a flat picture's planes. */
    enum Kind { SURFACE, FLAT }

    /** A new feed, as the window draws it. An edge. */
    static final Topic<Shown> SHOWN_TOPIC = Topic.edge(Shown.class);

    /**
     * A new feed: a surface's grid of {@code nx × ny × nz} node masses, rest fluid {@code restMass} a node, with the
     * light on its floor after it, {@code light} texels a side ({@code Caustics}); or a flat
     * picture's planes, {@code nx × ny}.
     *
     * @param id counts up from one, each kind on its own: a newer one is shown in place of an older
     */
    record Shown(Kind kind, long id, Feed feed, int nx, int ny, int nz, double restMass, int light) {
    }

    /** The window draws feed {@code id} of {@code kind} now: the older ones of that kind may go. An edge. */
    static final Topic<Showing> SHOWING_TOPIC = Topic.edge(Showing.class);

    record Showing(Kind kind, long id) {
    }

    /** The readings, the newest only: what the physics lane last measured. A sample. */
    static final Topic<Report> REPORT_TOPIC = Topic.state(Report.class);

    /**
     * One report.
     *
     * @param scenario   the scenario running, or null before the first has started
     * @param starting   the scenario a start is being made for, or null when none is
     * @param heading    what is being simulated, above the readout's lines
     * @param lines      the readout's lines physics knows: every line but the scenario, the view, the time and the keys
     * @param figures    the same numbers, for the panel
     * @param scales     what the flat picture's colours span, for its last step
     * @param keepingUp  world time over wall time at the speed asked for, lately: 1 is on time
     * @param stepEveryMs a step's wall time at the speed asked for: what the world's grid asks
     */
    record Report(Scenario scenario, Scenario starting, String heading, Lines lines, Figures figures, Scales scales,
                  double keepingUp, double stepEveryMs) {

        static Report waiting(Scenario starting) {
            return new Report(null, starting, "", Lines.NONE, Figures.NONE, null, 1, 1000 / 60.0);
        }
    }

    /** The readout's lines the physics lane writes, each empty for none. */
    record Lines(String scale, String backend, String steps, String volume, String depth, String froude,
                 String courant, String broken, String heat, String alarm) {

        static final Lines NONE = new Lines("", "", "", "", "", "", "", "", "", "");

        static Lines of(Map<Line, String> lines) {
            return new Lines(lines.getOrDefault(Line.SCALE, ""), lines.getOrDefault(Line.BACKEND, ""),
                    lines.getOrDefault(Line.STEPS, ""), lines.getOrDefault(Line.VOLUME, ""),
                    lines.getOrDefault(Line.DEPTH, ""), lines.getOrDefault(Line.FROUDE, ""),
                    lines.getOrDefault(Line.COURANT, ""), lines.getOrDefault(Line.BROKEN, ""),
                    lines.getOrDefault(Line.HEAT, ""), lines.getOrDefault(Line.ALARM, ""));
        }

        /** Each line and its text, in the readout's order. */
        void each(java.util.function.BiConsumer<Line, String> out) {
            out.accept(Line.SCALE, scale);
            out.accept(Line.BACKEND, backend);
            out.accept(Line.STEPS, steps);
            out.accept(Line.VOLUME, volume);
            out.accept(Line.DEPTH, depth);
            out.accept(Line.FROUDE, froude);
            out.accept(Line.COURANT, courant);
            out.accept(Line.BROKEN, broken);
            out.accept(Line.HEAT, heat);
            out.accept(Line.ALARM, alarm);
        }
    }

    /**
     * The panel's numbers.
     *
     * @param three            the running scenario is three-dimensional
     * @param surface          its water can be drawn as a surface: its simulation shares the window's device
     * @param simTime          seconds of the world's time since the scenario started, counted by its finished steps
     * @param dt               the step's length in that time
     * @param substeps         steps of the fluid in one of the world's steps, a sixtieth of a second
     * @param stepMs           what one of the world's steps costs on the physics lane, its readbacks included, averaged
     * @param courant          the acoustic Courant number
     * @param courantLimit     the most it may be
     * @param compression      the density 99% of particles are below, against rest
     * @param compressionLimit the most it may be
     * @param problems         what has gone wrong since the last start, in words, one per line
     * @param particles        how many there are
     * @param activeParticles  how many hold mass
     * @param grid             nodes along a side
     */
    record Figures(boolean three, boolean surface, double simTime, double dt, int substeps, double stepMs,
                   double courant, double courantLimit, double compression, double compressionLimit, String problems,
                   long particles, long activeParticles, int grid) {

        static final Figures NONE = new Figures(false, true, 0, 0, 0, 0, 0, 0.45, 1, 1.5, "", 0, 0, 0);
    }

    /** A key: what the user asked of the window. An edge. */
    static final Topic<Press> PRESS_TOPIC = Topic.edge(Press.class);

    record Press(Act act, View view) {
        Press(Act act) {
            this(act, null);
        }
    }

    enum Act { SHOW, NEXT_SCENARIO, RESET, PAUSE, STEP, STABILITY, SLICE, VOLUME, FASTER, SLOWER }

    /** The window's beat: the panel brought up to date, and what it asks for told. An edge. */
    static final Topic<Beat> BEAT_TOPIC = Topic.edge(Beat.class);

    record Beat() {
    }
}
