package dev.vexelray.sim.rigid.demo;

import dev.vexelray.gui.core.Gui;
import dev.vexelray.gui.core.Node;
import dev.vexelray.gui.core.layout.LayoutEnums.Direction;
import dev.vexelray.gui.core.layout.Length;
import dev.vexelray.gui.core.style.Role;
import dev.vexelray.gui.widget.Button;
import dev.vexelray.gui.widget.Inspector;
import dev.vexelray.sim.core.gui.DemoLook;
import dev.vexelray.sim.core.gui.Pick;
import dev.vexelray.sim.rigid.demo.Controls.Solver;
import dev.vexelray.sim.rigid.gui.RigidRunner;

import java.util.List;
import java.util.Map;

/**
 * The right-hand side: the transport, the settings, and the readings they move.
 *
 * <p>The settings are an {@link Inspector} of {@link Pick} rows, each a menu of the values worth comparing, so that
 * flipping between two is one click. The panel holds no values: {@link Screen} tells it them ({@link #values}) and hears
 * what the user picks as {@link Inspector.Edited}, by the row ids here.
 */
final class Panel {

    static final String SCENARIO = "scenario";
    static final String SOLVE = "solve";
    static final String RELAXATION = "relaxation";
    static final String RESTITUTION = "restitution";
    static final String FRICTION = "friction";
    static final String ROLLING = "rolling";
    static final String SUBSTEPS = "substeps";
    static final String ITERATIONS = "iterations";
    static final String SPEED = "speed";
    static final String SQUASH = "squash";
    static final String RUNS_ON = "runs-on";

    private final Inspector settings;
    private final Button reset;
    private final Button pause;
    private final Node node;

    Panel(Gui gui, Readings readings) {
        reset = new Button(gui, "Reset").name("reset");
        pause = new Button(gui, "Pause").name("pause");
        for (Button b : new Button[] {reset, pause}) {
            b.node().width(Length.grow(1f));
        }
        gui.landmark("transport.reset", reset.node());
        gui.landmark("transport.pause", pause.node());
        Node transport = gui.row().width(Length.FILL).gap(DemoLook.GAP).children(reset.node(), pause.node());

        settings = new Inspector(gui).name("settings").add(
                new Pick<>(SCENARIO, "Scenario", "Scenario", List.of(Scenario.values()), s -> s.label),
                new Pick<>(SOLVE, "Solver", "Solve", Controls.SOLVES, Controls::solveLabel),
                new Pick<>(RELAXATION, "Solver", "Relaxation", List.of(Solver.values()), s -> s.label),
                new Pick<>(RESTITUTION, "Solver", "Restitution", Controls.RESTITUTIONS,
                        e -> e == 0 ? "None" : String.valueOf(e)),
                new Pick<>(FRICTION, "Solver", "Friction", Controls.FRICTIONS,
                        mu -> mu == 0 ? "None" : String.valueOf(mu)),
                new Pick<>(ROLLING, "Solver", "Rolling", Controls.ROLLINGS,
                        mu -> mu == 0 ? "None" : String.valueOf(mu)),
                new Pick<>(SUBSTEPS, "Solver", "Substeps", Controls.SUBSTEPS, String::valueOf),
                new Pick<>(ITERATIONS, "Solver", "Iterations", Controls.ITERATIONS, String::valueOf),
                new Pick<>(SPEED, "Running", "Speed", Controls.SPEEDS, Controls::speedLabel),
                new Pick<>(SQUASH, "Picture", "Squash", Controls.SQUASHES, g -> g == 0 ? "None" : g + "×"),
                new Pick<>(RUNS_ON, "Running", "Runs on", List.of(RigidRunner.Backend.values()), b -> b.label));

        Node heading = gui.text("Readings").font(DemoLook.UI).textSize(DemoLook.HEADING)
                .textColor(gui.theme().color(Role.INK));
        node = gui.column().direction(Direction.COLUMN)
                .width(Length.rem(26)).height(Length.FILL)
                .gap(DemoLook.GAP).padding(DemoLook.WIDE, DemoLook.WIDE)
                .background(gui.theme().color(Role.PANEL))
                .children(transport, settings.node(), heading, readings.node());
    }

    Node node() {
        return node;
    }

    Button reset() {
        return reset;
    }

    Button pause() {
        return pause;
    }

    /** The address the settings' edits come from, and their values go to. */
    String address() {
        return settings.address();
    }

    /** Every row's value, as the settings are told them. */
    Inspector.Values values(Controls c) {
        return new Inspector.Values(address(), Map.ofEntries(
                Map.entry(SCENARIO, c.scenario), Map.entry(SOLVE, c.solve), Map.entry(RELAXATION, c.solver),
                Map.entry(RESTITUTION, c.restitution), Map.entry(FRICTION, c.friction),
                Map.entry(ROLLING, c.rolling), Map.entry(SUBSTEPS, c.substeps), Map.entry(ITERATIONS, c.iterations),
                Map.entry(SPEED, c.speed), Map.entry(SQUASH, c.squash), Map.entry(RUNS_ON, c.backend)));
    }

    /** The pause button says what pressing it does. */
    void paused(boolean paused) {
        pause.label(paused ? "Resume" : "Pause");
    }

    void close() {
        settings.close();
    }
}
