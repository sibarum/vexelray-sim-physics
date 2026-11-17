package dev.vexelray.sim.rigid.demo;

import dev.vexelray.gui.core.Gui;
import dev.vexelray.gui.core.Node;
import dev.vexelray.gui.core.layout.LayoutEnums.Direction;
import dev.vexelray.gui.core.layout.Length;
import dev.vexelray.gui.core.style.Role;
import dev.vexelray.sim.core.gui.DemoLook;
import dev.vexelray.sim.rigid.box.Boxes;
import dev.vexelray.sim.rigid.sphere.SphereStep;
import dev.vexelray.sim.rigid.demo.Messages.Report;

import java.util.EnumMap;
import java.util.Map;

/**
 * The numbers beside the picture: the ones the sweep prints, live, in words someone who has not read the code can
 * follow. Every line exists from the start and keeps its place, so a reading changing never moves anything else, and
 * a line is rewritten only when its text changes.
 */
final class Readings {

    enum Line { ABOUT, TIME, OVERLAP, ENERGY, SPEED, SOLVE, COST, DILATION, PROBLEM, KEYS }

    private final Node panel;
    private final Map<Line, Node> nodes = new EnumMap<>(Line.class);
    private final Map<Line, String> shown = new EnumMap<>(Line.class);

    Readings(Gui gui) {
        panel = gui.column().direction(Direction.COLUMN)
                .width(Length.FILL)
                .gap(DemoLook.TIGHT);
        Node[] children = new Node[Line.values().length];
        for (Line line : Line.values()) {
            Role ink = line == Line.PROBLEM ? Role.DANGER : line == Line.KEYS || line == Line.ABOUT ? Role.DIM : Role.INK;
            Node node = gui.text(" ")
                    .width(Length.FILL)
                    .font(line == Line.ABOUT || line == Line.KEYS ? DemoLook.UI : DemoLook.MONO)
                    .textSize(line == Line.KEYS ? DemoLook.SMALL : DemoLook.LABEL)
                    .textColor(gui.theme().color(ink));
            gui.landmark("reading." + line.name().toLowerCase(java.util.Locale.ROOT), node);
            nodes.put(line, node);
            children[line.ordinal()] = node;
        }
        panel.children(children);
        set(Line.KEYS, "Space pause · R reset · N next scenario · = - speed · drag to turn · wheel to zoom");
    }

    Node node() {
        return panel;
    }

    /**
     * What the physics lane last reported. While a simulation is being made, only that it is. The picture's cost is not
     * here: the host draws it, beside every other node, and the frame time is the window's.
     */
    void show(Report r, boolean paused) {
        set(Line.ABOUT, r.scenario().about);
        set(Line.DILATION, paused ? "World speed       held"
                : String.format("World speed       %3.0f%% · %d forgiven · a step %.1f ms",
                100 * r.dilation(), r.forgiven(), r.stepNanos() / 1e6));
        set(Line.PROBLEM, !r.problem().isEmpty() ? r.problem()
                : r.broken() ? "A position or velocity is not a number." : "");
        if (r.building()) {
            set(Line.TIME, "Building the kernels…");
            return;
        }
        boolean boxes = r.scenario().boxes();
        set(Line.TIME, String.format("%s %.2f s simulated · %d %s · %d×%d per step", paused ? "Paused at" : "",
                r.simulated(), r.bodies(), boxes ? "boxes" : "spheres", r.substeps(), r.iterations()).trim());
        String cost = String.format("Step %.2f ms (GPU %.2f) · hand-back %.2f · on %s", r.stepMillis(),
                r.gpuMillis(), r.handBackMillis(), r.where());
        if (boxes) {
            set(Line.OVERLAP, String.format("Contacts          %d pairs touching, %d points, %d rounds", r.touching(),
                    r.points(), r.boxRounds()));
            set(Line.ENERGY, !r.read() ? "" : String.format("Moving energy     %.2e J (%.2e turning)",
                    r.kinetic(), r.rotational()));
            set(Line.SPEED, !r.read() ? "" : String.format("Fastest box       %.3f m/s", r.fastest()));
            set(Line.SOLVE, String.format("Soft step         %.0f Hz contacts, %d sweeps a substep", Boxes.CONTACT_HERTZ,
                    Boxes.WALL_PASSES));
            set(Line.COST, cost);
            return;
        }
        if (r.read()) {
            set(Line.OVERLAP, String.format("Deepest overlap   %5.1f%% of a radius", 100 * r.overlap()));
            set(Line.ENERGY, String.format("Moving energy     %.2e J", r.kinetic()));
            set(Line.SPEED, String.format("Fastest sphere    %.3f m/s", r.fastest()));
        }
        set(Line.SOLVE, solve(r));
        set(Line.COST, cost);
    }

    /**
     * How the contacts were solved: Jacobi, every sphere against the state before the pass; or Gauss–Seidel, run until
     * every contact is solved, with what that took a step.
     */
    private static String solve(Report r) {
        if (r.solve() == SphereStep.Solve.JACOBI) {
            return "Solve             Jacobi, every sphere at once";
        }
        String solved = String.format("Every contact solved · %.0f rounds, %.1f waits", r.rounds(),
                r.waits());
        return r.unlisted() == 0 ? solved
                : solved + String.format(" · %d contacts did not fit the list and were not", r.unlisted());
    }

    private void set(Line line, String text) {
        String value = text.isEmpty() ? " " : text;
        if (!value.equals(shown.get(line))) {
            shown.put(line, value);
            nodes.get(line).text(value);
        }
    }
}
