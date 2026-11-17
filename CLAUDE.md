# Working in this repo

`vexelray-sim-physics` is VexelRay's simulations, on SupirVast and the VexelRay stack, in one repository since
2026-11-12. Each folder was a repository of its own and keeps its own README, `docs/` and `docs/TODO.md`:

| Folder | What it is |
| --- | --- |
| `vexelray-sim-core` | What the simulations share: `AppCompute` (the lent compute queue), `ShownRing` and `KeptSlots` (finished steps to a picture), `Orbit`, `Dial`, `DemoLook`. Infrastructure, never technique. Code the fluid and the rigid bodies both need goes here, not in both |
| `vexelray-sim-fluid` | The fluid solver and its experiments, and the Fluid Sim demo |
| `vexelray-sim-rigid` | The rigid-body solver and its experiments, and the Rigid Sim demo. The demo whose pattern the fluid's follows: its `docs/physics-timing.md` is the plan for how physics is run and shown; read it and its latest commits before trusting the fluid's TODO about "the pattern" |
| `vexelray-sim-physics-core`, `-gui` | The two coupled both ways, and the front door. [docs/](docs) at the root is the coupling's |

**The fluid and the rigid bodies do not depend on each other**, and the coupling belongs to neither. Keep it so: a
fluid module never takes a rigid one as a dependency, or the other way. What both must agree on goes in sim-core.

Anything you notice and do not fix goes in the TODO of the folder it is about (the root `docs/TODO.md` for the
coupling). An entry is deleted when it is done, not ticked.

The rest of the stack is in sibling checkouts under `C:\Users\User\Documents\GitHub\`, all the author's own and all
modifiable:

| Repo | What it gives this one |
| --- | --- |
| **supirvast** | The IR, the kernels' backends, `PassRunner`, `Accelerator`, `GpuContext`, timelines |
| **kronometer** | The world's clock (`Dilated`), tempos, `Ratio` |
| **vexelray-framework** | The application framework and the annotation processor that writes `FluidDemoWiring` and the rigid demo's wiring. Its `docs/threading.md` and `docs/components.md` are the rules the processor enforces |
| **vexelray-gui**, **vexelray** | The window, widgets, the automation socket; the engine, `SampledColorTarget.renderInto` with a timeline wait |
| **vexelray-dist** | Builds and ships the two demos: it names them `vexelray-sim-physics/vexelray-sim-fluid` and `.../vexelray-sim-rigid`, each with its own `installer.json` |

## Building and testing

- `mvn -o install` at the root builds and tests everything here in order. One folder alone, with what it needs:
  `mvn -o install -pl vexelray-sim-fluid/vexelray-sim-fluid-demo -am`. A change in a sibling repository is seen here
  only once it is `mvn install`ed there.
- `mvn install` runs the tests that take seconds. `-Pphysics` adds the ones that run seconds of simulated time: about
  eight minutes for the fluid's. `-Dflip.sweep=true` runs the fluid's sweeps and benchmarks, `-Drigid.sweep=true` the
  rigid solvers'. The 2D `ParticleSimulation` has `ParticleSimulationTest` (on an application's device
  against one of its own); the 3D one has `PreparedSimulationTest` and `SharedGridMarchTest`.
- **Other sessions may be working in the siblings at the same time**, and reinstalling their jars mid-build. A burst of
  `NoClassDefFoundError: Could not initialize class ...Accelerator` across GPU tests that did not change is that, not a
  regression: compare `git log` in the sibling and the jar's time in `~/.m2` with when the run started, and run again
  once it is quiet. The same goes for files in this repo that change under you (it happened to the native-image
  metadata): they are likely another session's, so ask rather than revert.
- There is no Python on this machine; script with bash, PowerShell or a single-file `java Foo.java`.

## The framework's rules, as they bite the demos

The processor turns these into compile errors, with good messages; knowing them first saves a round trip.

- **A message crossing a lane must be deeply immutable** (T2.4): records, primitives, strings, enums. A record holding
  a `Map` or `List` is refused, which is why `Scenario.Tuning` is a record of doubles and a bitmask.
- **`COALESCE_LATEST` is a mailbox of one** whose message is replaced: right for samples (`Tune`, `Look`, `Next`) and
  for `Start`, where only the newest start is worth making. An edge (`Step`) keeps the default `FAIL` with a capacity.
- **Placement is declared, never written.** `Placements` is public only because generated code needs it; calling it
  from a hand-written wiring is what rulings 1 and 2 in vexelray-framework's `components.md` closed. A component means
  generated wiring.
- **The generated `AppInfo` accepts only `@Setting` keys as flags.** The demo's settings are made from the scenarios
  at run time, so `Controls.asProperties` turns their flags into properties before the framework parses the command
  line. A new setting is added to `Controls.keys()`; one that is removed goes in `Controls.RETIRED`, so `forget` still
  clears it from an old settings file.
- **A provider may take `Shell`** (it is then built in `ATTACH`). `Session` does, for `shell.deadline` and
  `shell.wake`. `Settings` and `Launch` are there from `CONFIG`.
- **A part built before the window must hold nothing made on the device**: it is closed after the device is. `Ui`
  builds the views; `Session` closes them.

## Running and driving the demos

**The rigid demo is on 0.2** and in the default build (ported 2026-11-17). **The fluid demo is off until its port**
(root `docs/TODO.md`, first item): the default build leaves it out, and `-Pdemos` adds it. The fluid notes below are
from 0.1, and will hold again.

From the root, once installed:

```bash
mvn -o -pl vexelray-sim-rigid/vexelray-sim-rigid-demo exec:exec -Dautomation=0
```

On the rigid demo:

- `await reading.time simulated` first; `find reading.` reads every reading line (time, overlap, energy, cost and where
  it runs, world speed). The transport is `@transport.reset` and `@transport.pause`; keys `N` (next scenario), `R`,
  `=`/`-` (speed), `SPACE`.
- **`settle` never settles while the world runs**, since the picture asks for every frame then; a verb that settles
  first (`resize`) needs the world paused. Await a reading instead.
- The panel's menus are not landmarked: pause, `resize 1280x1600` so the whole panel shows, `click <x>,<y>` on the
  menu, `settle`, then click the option. Close with `click 1257,16` (the close box at the default size), which runs
  the shutdown order and logs `stopped: rigid-sim`.

It prints `automation: localhost:<port>`. Drive it with **`ottermate`**, which is built and lives at
`../vexelray-gui/vexelray-gui-automation-cli/ottermate` (`ottermate.cmd` on Windows). It may not be on a shell's
`PATH`, so look there before deciding it is missing; its guide is `vexelray-gui/docs/guides/ottermate.md`.

```bash
../vexelray-gui/vexelray-gui-automation-cli/ottermate --port <port> --script steps.txt
../vexelray-gui/vexelray-gui-automation-cli/ottermate --script steps.txt --launch mvn.cmd -o -pl vexelray-sim-fluid/vexelray-sim-fluid-demo exec:exec -Dautomation=0
```

`--launch` starts the demo, reads its port, runs the script and shuts it down. What has worked, on the fluid demo:

- `await readout.scenario <text>` before anything else, since the first start is made on the physics lane; then
  `find readout.` reads every readout line at once (time, steps, world speed, drift, alarms), which says more than a
  screenshot. `shot <path>` takes the window; look at it.
- The scenario list's buttons are `@scenario.<name>` (`find Water` gives the ref to `click`), the transport is
  `@transport.*`.
- **After clicking a button, SPACE presses that button, not the pause shortcut.** Use the Pause button (`find Resume`
  / `find Pause`) or another key. `settle` between keys; keys sent back to back have been lost before (see the TODO).
- Close it by clicking the window's close box, which runs the shutdown order; `target/logs/` (`target-linux/logs/` on Linux) has the log and the probe.
- Things worth reading off the readout when checking timing: `world at N%` (the `Dilated` clock's dilation: 100% is
  real time, lower is the world slowed, by design), `a step every N ms`, and the panel's frame time, which should
  stay at the display's rate whatever the physics costs.
