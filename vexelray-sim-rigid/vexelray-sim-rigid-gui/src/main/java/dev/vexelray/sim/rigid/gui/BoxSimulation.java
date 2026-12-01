package dev.vexelray.sim.rigid.gui;

import dev.supirvast.vastir.tools.Accelerator;
import dev.supirvast.vastir.tools.Completion;
import dev.supirvast.vastir.tools.DispatchSequence;
import dev.supirvast.vastir.tools.GpuContext;
import dev.supirvast.vastir.tools.PassRunner;
import dev.supirvast.vastir.tools.ResidentBuffer;
import dev.vexelray.sim.core.coupling.Load;
import dev.vexelray.sim.core.coupling.Solid;
import dev.vexelray.sim.core.gui.Recording;
import dev.vexelray.sim.rigid.box.BoxDiagnostics;
import dev.vexelray.sim.rigid.box.BoxStep;
import dev.vexelray.sim.rigid.box.BoxStepper;
import dev.vexelray.sim.rigid.box.Boxes;
import dev.vexelray.sim.rigid.sphere.SphereStepper;

/**
 * Boxes in a walled box, stepped on resident buffers: {@link BoxStep} on a {@link PassRunner}, as
 * {@link SphereSimulation} steps spheres. A box step is one list, recorded once, which waits for nothing until the
 * end; so far boxes meet only the walls.
 *
 * <p>Made in two halves, as the spheres' is: the constructor allocates and registers, which is slow and may run on any
 * thread; everything after is the owning thread's.
 */
public final class BoxSimulation implements RigidSimulation {

    /** A box step solves no list, so it waits for nothing and has no rounds to report. */
    private static final SphereStepper.Report SOLVED = new SphereStepper.Report(0, 0, 0, 0);

    private final Accelerator accelerator;
    private final BoxStep step;
    private final PassRunner runner;
    private final BoxStepper stepper;
    private BoxStepper.Report last = new BoxStepper.Report(0, 0, 0, 0, 0);
    /** What {@link #start} was given that the state does not hold: each body's half-extents, shape and inverse mass. */
    private float[][] half;
    private float[] shape;
    private float[] inverseMass;
    /** The force and torque from outside on each body ({@link Boxes#EXTERNAL}), as last written, as words. */
    private int[] external;
    /** Whether a step has run since the start, so its report is there to read. */
    private boolean reported;

    /** {@code step} on {@code context}, or on a device of its own if that is null. */
    public BoxSimulation(GpuContext context, BoxStep step) {
        this(context == null ? new Accelerator() : Accelerator.on(context), step);
    }

    /** {@code step} on the CPU, through Truffle. */
    public static BoxSimulation onCpu(BoxStep step) {
        return new BoxSimulation((Accelerator) null, step);
    }

    private BoxSimulation(Accelerator accelerator, BoxStep step) {
        this.accelerator = accelerator;
        this.step = step;
        this.runner = accelerator == null ? PassRunner.cpu(step, Boxes.WORKGROUP, PassRunner.NO_SUBGROUP)
                : PassRunner.gpu(accelerator, step, Boxes.WORKGROUP, PassRunner.NO_SUBGROUP);
        this.stepper = new BoxStepper(step);
        runner.prepare(step.step(0));
    }

    @Override
    public Shape shape() {
        return Shape.BOXES;
    }

    @Override
    public int bodies() {
        return step.boxes;
    }

    @Override
    public int shownWords() {
        return Boxes.SHOWN_STRIDE * step.boxes;
    }

    public int substeps() {
        return step.substeps;
    }

    /**
     * Starts from this state, each array as long as the body count: centres, velocities, angular velocities in the
     * world's frame, orientations ({@code qx, qy, qz, qw}), half-extents ({@code hx, hy, hz}), shapes
     * ({@code Boxes.BOX_SHAPE} or {@code SPHERE_SHAPE}, a sphere's radius in all three half-extents) and inverse
     * masses. The angular velocities are written as the angular momentum they make, which is what a body keeps.
     */
    public void start(float[] x, float[] y, float[] z, float[] u, float[] v, float[] w, float[][] spin, float[][] q,
                      float[][] half, float[] shape, float[] im, int[] params) {
        runner.clear();
        step.constants().forEach(runner::write);
        this.half = new float[][] {half[0].clone(), half[1].clone(), half[2].clone()};
        this.shape = shape.clone();
        this.inverseMass = im.clone();
        this.external = new int[step.boxes * Boxes.EXTERNAL_WORDS];
        this.reported = false;
        float[][] momentum = new float[3][step.boxes];
        for (int s = 0; s < step.boxes; s++) {
            if (im[s] <= 0) {
                continue;
            }
            double[] l = BoxDiagnostics.momentum(new double[] {spin[0][s], spin[1][s], spin[2][s]},
                    new double[] {q[0][s], q[1][s], q[2][s], q[3][s]},
                    Boxes.inertia(shape[s], 1 / im[s], half[0][s], half[1][s], half[2][s]));
            for (int a = 0; a < 3; a++) {
                momentum[a][s] = (float) l[a];
            }
        }
        String[][] names = {{"x", "y", "z"}, {"u", "v", "w"}, {"lx", "ly", "lz"}, {"hx", "hy", "hz"}};
        float[][][] values = {{x, y, z}, {u, v, w}, momentum, half};
        for (int f = 0; f < names.length; f++) {
            for (int a = 0; a < 3; a++) {
                runner.write(names[f][a], values[f][a]);
            }
        }
        String[] turn = {"qx", "qy", "qz", "qw"};
        for (int k = 0; k < 4; k++) {
            runner.write(turn[k], q[k]);
        }
        runner.write("im", im);
        runner.write("shape", shape);
        runner.write("params", params);
        runner.write("shown", Boxes.shownAtStart(x, y, z, q, half, shape));
    }

    /**
     * A force and torque from outside on {@code body}, from the next step on, until it is told again: what a fluid did
     * to it, as the boundary contract has it (sim-core's {@link Load}). Gravity stays the parameters'.
     */
    public void load(int body, Load load) {
        double[] values = {load.fx(), load.fy(), load.fz(), load.tx(), load.ty(), load.tz()};
        for (int k = 0; k < values.length; k++) {
            external[body * Boxes.EXTERNAL_WORDS + k] = Float.floatToRawIntBits((float) values[k]);
        }
        // Mapped on a GPU: written where it is, seen by the next step's submission, with none of its own. On the CPU the
        // buffer is a host array, and a write is the same thing.
        if (runner.onDevice()) {
            runner.resident(Boxes.EXTERNAL).poke(external);
        } else {
            runner.write(Boxes.EXTERNAL, external);
        }
    }

    /**
     * {@code body} as a fluid sees it (sim-core's {@link Solid}): where it is, how it is turned, its half-extents, and how
     * it moves, its angular velocity worked out from the angular momentum it keeps. After a step, read where the step's
     * last pass left it ({@link Boxes#report}), with no submission; before the first, read back.
     */
    public Solid solid(int body) {
        float[][] now = reported ? reported() : state();
        double[] q = {now[9][body], now[10][body], now[11][body], now[12][body]};
        double[] moment = Boxes.inertia(shape[body], 1 / inverseMass[body], half[0][body], half[1][body],
                half[2][body]);
        double[] omega = BoxDiagnostics.spin(new double[] {now[6][body], now[7][body], now[8][body]}, q, moment);
        return new Solid(now[0][body], now[1][body], now[2][body], q[0], q[1], q[2], q[3], half[0][body],
                half[1][body], half[2][body], now[3][body], now[4][body], now[5][body], omega[0], omega[1], omega[2]);
    }

    /** New parameters ({@link Boxes#params}), from the next step on. */
    public void params(int[] params) {
        runner.write("params", params);
    }

    @Override
    public SphereSimulation.StepReport stepAndWait() {
        long start = System.nanoTime();
        Completion[] done = new Completion[1];
        int[] submissions = new int[1];
        last = stepper.step(new BoxStepper.Runner() {
            @Override
            public void run(java.util.List<dev.supirvast.vastir.pass.Pass> passes) {
                done[0] = runner.run(passes);
                submissions[0]++;
            }

            @Override
            public int[] runAndRead(java.util.List<dev.supirvast.vastir.pass.Pass> passes, String buffer) {
                run(passes);
                done[0].await();
                return runner.read(buffer);
            }

            @Override
            public void write(String buffer, int[] values) {
                runner.write(buffer, values);
            }
        });
        runner.finish();
        reported = true;
        return new SphereSimulation.StepReport(SOLVED, submissions[0], System.nanoTime() - start,
                done[0].gpuNanos().orElse(0));
    }

    /**
     * A lone box's step appended to {@code sequence}, another's, on {@code accelerator} of the same context: so a coupling
     * records a fluid's part, its own kernels and the step as one submission ({@link Recording}). Each run of the sequence
     * is a step; say so with {@link #stepped} once it has been submitted, so {@link #solid} reads where the step left the
     * box.
     *
     * @throws IllegalStateException for boxes that may meet, whose step waits mid-way for their contacts
     */
    public void recordStep(Accelerator accelerator, DispatchSequence.Builder sequence) {
        if (step.slots != 0) {
            throw new IllegalStateException("boxes that may meet wait mid-step for their contacts; only a lone box's"
                    + " step can be recorded whole");
        }
        Recording.append(accelerator, sequence, step.step(0), runner::resident, Boxes.WORKGROUP,
                PassRunner.NO_SUBGROUP);
    }

    /** A step {@linkplain #recordStep recorded elsewhere} has been submitted: its report is the one to read. */
    public void stepped() {
        reported = true;
    }

    /** Waits for every step submitted so far, here or on another accelerator of the same context. */
    public void finish() {
        runner.finish();
    }

    /** {@code body}'s mass, in kilograms, as {@link #start} gave it. */
    public double mass(int body) {
        return 1 / inverseMass[body];
    }

    /** {@code body}'s moments of inertia about its own axes, in kilogram square metres ({@link Boxes#inertia}). */
    public double[] moment(int body) {
        return Boxes.inertia(shape[body], 1 / inverseMass[body], half[0][body], half[1][body], half[2][body]);
    }

    /**
     * The resident buffer behind one of the step's buffers ({@link Boxes#STATE}'s fields, {@link Boxes#EXTERNAL}): for a
     * kernel on the same device that reads where the boxes are, or writes what pushes them.
     */
    public ResidentBuffer resident(String name) {
        if (!step.buffers().containsKey(name)) {
            throw new IllegalArgumentException("no buffer named '" + name + "'; it has " + step.buffers().keySet());
        }
        return runner.resident(name);
    }

    /** The state as the last step's {@link Boxes#report} left it, read where it is, in {@link #state}'s shape. */
    private float[][] reported() {
        int[] words = runner.peek(Boxes.REPORTED);
        int fields = Boxes.STATE.length;
        float[][] out = new float[fields][step.boxes];
        for (int s = 0; s < step.boxes; s++) {
            for (int k = 0; k < fields; k++) {
                out[k][s] = Float.intBitsToFloat(words[s * fields + k]);
            }
        }
        return out;
    }

    /** What the last step took: the touching pairs, their points, and the rounds they were sorted into. */
    public BoxStepper.Report last() {
        return last;
    }

    /**
     * The state, read back: {@code x, y, z, u, v, w}, the angular momentum {@code lx, ly, lz}, and the orientation
     * {@code qx, qy, qz, qw}.
     */
    public float[][] state() {
        String[] names = {"x", "y", "z", "u", "v", "w", "lx", "ly", "lz", "qx", "qy", "qz", "qw"};
        float[][] out = new float[names.length][];
        for (int k = 0; k < names.length; k++) {
            out[k] = runner.floats(names[k]);
        }
        return out;
    }

    @Override
    public int[] readShown() {
        return runner.read("shown");
    }

    @Override
    public String where() {
        return accelerator == null ? "the CPU (Truffle)" : accelerator.capabilities().deviceName();
    }

    @Override
    public ResidentBuffer shown() {
        return runner.onDevice() ? runner.resident("shown") : null;
    }

    @Override
    public Accelerator accelerator() {
        return accelerator;
    }

    @Override
    public void close() {
        runner.close();
        if (accelerator != null) {
            accelerator.close();
        }
    }
}
