package dev.vexelray.sim.rigid.demo;

import dev.vexelray.gui.core.Feed;
import dev.vexelray.sim.rigid.gui.RigidRunner;
import dev.vexelray.sim.rigid.gui.Shape;
import dev.vexelray.sim.rigid.sphere.SphereStep;
import sibarum.atchung.Topic;

/**
 * What {@link Screen} and {@link Physics} tell each other: the topics, declared once, and what each carries. Every
 * payload is a record of values, so it crosses between the GUI thread and the physics lane as if it had crossed a wire;
 * the one handle among them is a {@link Feed}, which is made to be shared.
 */
final class Messages {

    private Messages() {
    }

    /**
     * A simulation of this shape, made on the physics lane and started from the scenario's start, or from where the
     * running one has got to if {@code carry} and the scenario is the same, solved by {@code solve}, on {@code backend}.
     * An edge: every one is acted on.
     */
    static final Topic<Build> BUILD_TOPIC = Topic.edge(Build.class);

    record Build(Scenario scenario, SphereStep.Solve solve, int substeps, int iterations, boolean carry, double omega,
                 boolean averaged, double restitution, double friction, double rolling,
                 RigidRunner.Backend backend) {
    }

    /**
     * How the solve relaxes, how springy contacts are and how they grip and resist rolling, from the next step on. A
     * sample: only the newest matters.
     */
    static final Topic<Relax> RELAX_TOPIC = Topic.state(Relax.class);

    record Relax(double omega, boolean averaged, double restitution, double friction, double rolling) {
    }

    /**
     * How fast the world runs against the wall's time, {@code num/den}, and whether it is held. A sample: only the
     * newest matters.
     */
    static final Topic<Pace> PACE_TOPIC = Topic.state(Pace.class);

    record Pace(long num, long den, boolean paused) {
    }

    /**
     * Run the next step, if one is due: the physics lane's to itself, by its timer, as a step comes due. A sample, so a
     * burst of them is one wake.
     */
    static final Topic<Next> NEXT_TOPIC = Topic.state(Next.class);

    record Next() {
    }

    /**
     * A new simulation, as the picture draws it: its steps are kept in {@code feed}, {@code bodies} of {@code shape} in a
     * box {@code sx × sy × sz} metres, a step every {@code stepNanos} of the wall's time at the running speed. An edge.
     */
    static final Topic<Shown> SHOWN_TOPIC = Topic.edge(Shown.class);

    record Shown(long generation, Feed feed, Shape shape, int bodies, double sx, double sy, double sz) {
    }

    /** The picture draws generation {@code generation} now: the feeds before it may go. A sample. */
    static final Topic<Showing> SHOWING_TOPIC = Topic.state(Showing.class);

    record Showing(long generation) {
    }

    /** The readings, the newest only: what the physics lane last measured. A sample. */
    static final Topic<Report> REPORT_TOPIC = Topic.state(Report.class);

    /**
     * One report.
     *
     * @param scenario       what is running, or being built
     * @param building       whether a simulation is being made, the kernels lowered and compiled
     * @param bodies         how many spheres or boxes, for the running one
     * @param substeps       its substeps a step
     * @param iterations     its iterations a substep
     * @param simulated      seconds of world time run since the scenario started, counted by its finished steps
     * @param read           whether the state has been read back since the build: the five below are its readings
     * @param overlap        spheres: the deepest overlap, as a share of a radius
     * @param kinetic        the moving energy, in joules
     * @param rotational     boxes: the part of it that is turning
     * @param fastest        the fastest body's speed, in metres a second
     * @param broken         a position or velocity is not a number
     * @param stepMillis     a step's wall time on the physics lane, averaged
     * @param gpuMillis      a step's time on the GPU, averaged; zero on the CPU
     * @param handBackMillis from a step being done to its copy into the picture's feed submitted, averaged
     * @param where          where the simulation runs
     * @param solve          how it solves its contacts
     * @param rounds         Gauss–Seidel's rounds a step, averaged
     * @param waits          times a step waited to learn whether its contacts were all solved, averaged
     * @param unlisted       contacts that did not fit the list, and so were not solved, since the build
     * @param touching       boxes: pairs touching in the last step
     * @param points         boxes: contact points in the last step
     * @param boxRounds      boxes: rounds in the last step
     * @param dilation       world time over wall time at the running speed, since the last report: 1 is on time
     * @param forgiven       steps owed and forgiven since the build, rather than run in a burst
     * @param stepNanos      a step's wall time at the running speed: what the world's grid asks for
     * @param problem        why there is no physics, or an empty string
     */
    record Report(Scenario scenario, boolean building, int bodies, int substeps, int iterations, double simulated,
                  boolean read, double overlap, double kinetic, double rotational, double fastest, boolean broken,
                  double stepMillis, double gpuMillis, double handBackMillis, String where, SphereStep.Solve solve,
                  double rounds, double waits, long unlisted, int touching, int points, int boxRounds,
                  double dilation, long forgiven, long stepNanos, String problem) {

        static Report waiting(Scenario scenario, String problem) {
            return new Report(scenario, true, 0, 0, 0, 0, false, 0, 0, 0, 0, false, 0, 0, 0, "",
                    SphereStep.Solve.JACOBI, 0, 0, 0, 0, 0, 0, 1, 0, 0, problem);
        }
    }

    /** A key or a button: what the user asked of the screen. An edge. */
    static final Topic<Press> PRESS_TOPIC = Topic.edge(Press.class);

    record Press(Act act) {
    }

    enum Act { PAUSE, RESET, NEXT_SCENARIO, FASTER, SLOWER, HOME }
}
