package dev.vexelray.sim.rigid.demo;

import dev.vexelray.sim.rigid.gui.RigidRunner;
import dev.vexelray.sim.rigid.sphere.SphereStep;
import sibarum.kronometer.Ratio;

import java.util.List;

/**
 * What the user has asked for: {@link Screen}'s, on the GUI thread, and told to {@link Physics} as messages. The
 * values worth comparing for each setting, and the labels they are shown with. Every launch starts from the defaults.
 */
final class Controls {

    /** How the solve relaxes; see {@code Spheres}. */
    enum Solver {
        AVERAGED("Averaged, ω = 1", 1, true),
        CONSTANT("Constant, ω = 1", 1, false),
        HALF("Constant, ω = 0.5", 0.5, false);

        final String label;
        final double omega;
        final boolean averaged;

        Solver(String label, double omega, boolean averaged) {
            this.label = label;
            this.omega = omega;
            this.averaged = averaged;
        }
    }

    /** The playback speeds: exact ratios of the world's time to the wall's. */
    static final List<Ratio> SPEEDS = List.of(Ratio.of(1, 8), Ratio.of(1, 4), Ratio.of(1, 2), Ratio.of(1, 1),
            Ratio.of(2, 1));

    /** The solves the panel offers: every sphere at once, or contact by contact until every contact is solved. */
    static final List<SphereStep.Solve> SOLVES = List.of(SphereStep.Solve.JACOBI,
            SphereStep.Solve.GAUSS_SEIDEL_BY_CONTACT);

    /** Restitution: how much of a contact's closing speed it parts at. */
    static final List<Double> RESTITUTIONS = List.of(0.0, 0.3, 0.6, 0.9);

    /** Friction, static and kinetic alike: Coulomb's coefficient. Only Gauss–Seidel's contacts have it. */
    static final List<Double> FRICTIONS = List.of(0.0, 0.3, 0.5, 1.0);

    /** Rolling resistance: how much a contact resists its spheres turning against each other. Gauss–Seidel only. */
    static final List<Double> ROLLINGS = List.of(0.0, 0.1, 0.3, 0.5);

    /**
     * How much the picture squashes a sphere by what presses it: none, its overlaps just closed, and twice and four
     * times that. Only the picture: the solve never sees it.
     */
    static final List<Double> SQUASHES = List.of(0.0, 1.5, 3.0, 6.0);

    static final List<Integer> SUBSTEPS = List.of(1, 2, 5, 10, 20, 40);
    static final List<Integer> ITERATIONS = List.of(1, 2, 5, 10);

    Scenario scenario = Scenario.BIG_PILE;
    Solver solver = Solver.AVERAGED;
    SphereStep.Solve solve = SphereStep.Solve.GAUSS_SEIDEL_BY_CONTACT;
    double restitution;
    double friction;
    double rolling;
    double squash = 3.0;
    int substeps = 10;
    int iterations = 1;
    RigidRunner.Backend backend = RigidRunner.Backend.QUEUE;
    Ratio speed = Ratio.of(1, 1);
    boolean paused;

    Scenario nextScenario() {
        Scenario[] all = Scenario.values();
        return all[(scenario.ordinal() + 1) % all.length];
    }

    Ratio faster() {
        return SPEEDS.get(Math.min(SPEEDS.size() - 1, SPEEDS.indexOf(speed) + 1));
    }

    Ratio slower() {
        return SPEEDS.get(Math.max(0, SPEEDS.indexOf(speed) - 1));
    }

    static String solveLabel(SphereStep.Solve s) {
        return s == SphereStep.Solve.JACOBI ? "Jacobi" : "Gauss–Seidel";
    }

    static String speedLabel(Ratio r) {
        if (r.equals(Ratio.of(1, 1))) {
            return "Real time";
        }
        return (r.den() == 1 ? Long.toString(r.num()) : r.num() + "/" + r.den()) + "×";
    }
}
