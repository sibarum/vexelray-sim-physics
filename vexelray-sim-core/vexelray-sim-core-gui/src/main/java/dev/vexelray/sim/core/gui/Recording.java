package dev.vexelray.sim.core.gui;

import dev.supirvast.vastir.pass.Pass;
import dev.supirvast.vastir.tools.Accelerator;
import dev.supirvast.vastir.tools.DispatchSequence;
import dev.supirvast.vastir.tools.KernelColumn;
import dev.supirvast.vastir.tools.KernelSpec;
import dev.supirvast.vastir.tools.PassRunner;
import dev.supirvast.vastir.tools.ResidentBuffer;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;

/**
 * One submission made of several simulations' passes: a {@link DispatchSequence} on one accelerator, to which each
 * simulation appends its own passes over its own resident buffers. Two simulations on one context share its queue,
 * and a sequence's dispatches each see what the one before wrote, so a coupling can record the fluid's part of an
 * exchange, its own kernels and the body's step as one run, where a {@link PassRunner} each would be a submission
 * each, and pay a submission's fixed cost each.
 *
 * <p>The kernels are registered on the sequence's accelerator, compiled again there, and released with it; the buffers
 * stay their simulation's, which must outlive the sequence.
 */
public final class Recording {

    private Recording() {
    }

    /**
     * Appends {@code passes} to {@code sequence}, each pass's kernel registered on {@code accelerator}, the
     * sequence's, with {@code workgroup} and {@code subgroup} as the simulation's own runner has them, and bound to the
     * buffers {@code buffers} names.
     *
     * @param subgroup {@link PassRunner#NO_SUBGROUP} for passes with no subgroup operations
     */
    public static void append(Accelerator accelerator, DispatchSequence.Builder sequence, List<Pass> passes,
                              Function<String, ResidentBuffer> buffers, int workgroup, int subgroup) {
        for (Pass pass : passes) {
            List<ResidentBuffer> bound = new ArrayList<>();
            List<KernelColumn> columns = new ArrayList<>();
            for (int k = 0; k < pass.bindings().size(); k++) {
                var binding = pass.bindings().get(k);
                ResidentBuffer buffer = buffers.apply(pass.buffers().get(k));
                bound.add(buffer);
                columns.add(KernelColumn.output(binding.name(), binding.binding(), binding.element())
                        .withLength(buffer.elements()));
            }
            KernelSpec spec = new KernelSpec(pass.kernel(), columns).withWorkgroupSize(workgroup);
            if (subgroup != PassRunner.NO_SUBGROUP) {
                spec = spec.withSubgroupSize(subgroup);
            }
            sequence.dispatch(accelerator.register(spec).orElseThrow(), bound, pass.invocations());
        }
    }
}
