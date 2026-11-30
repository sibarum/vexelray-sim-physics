# Working in this repo

`vexelray-sim-physics` is VexelRay's simulations, on SupirVast and the VexelRay stack, in one repository since
2026-11-12. Each folder was a repository of its own and keeps its own README, `docs/` and `docs/TODO.md`:

| Folder | What it is |
| --- | --- |
| `vexelray-sim-core` | What the simulations share: the boundary contract (`Solid`, `Load`: what a body is to the fluid, and what the fluid does to it), `AppCompute` (the lent compute queue), `FeedKeeper` (finished steps into a device-written feed), `OrbitControl`, `Orbit`, `Dial`, `DemoLook`. Infrastructure, never technique. Code the fluid and the rigid bodies both need goes here, not in both |
| `vexelray-sim-fluid` | The fluid solver and its experiments, and the Fluid Sim demo |
| `vexelray-sim-rigid` | The rigid-body solver and its experiments, and the Rigid Sim demo. The demo whose pattern the fluid's follows: its `docs/physics-timing.md` is the 0.1 plan for how physics is run and shown, and its 0.2 port (2026-11-17) is what the fluid's followed |
| `vexelray-sim-physics-core`, `-gui`, `-demo` | The two coupled both ways (`Coupling`), and the front door; `-demo` is a box in water, both drawn in one picture. [docs/](docs) at the root is the coupling's |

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
  against one of its own); the 3D one has `PreparedSimulationTest`. The coupling's first
  test is `FloatingBoxTest` in vexelray-sim-physics-gui (`-Pphysics`, about 25 s on the GPU).
- **Other sessions may be working in the siblings at the same time**, and reinstalling their jars mid-build. A burst of
  `NoClassDefFoundError: Could not initialize class ...Accelerator` across GPU tests that did not change is that, not a
  regression: compare `git log` in the sibling and the jar's time in `~/.m2` with when the run started, and run again
  once it is quiet. The same goes for files in this repo that change under you (it happened to the native-image
  metadata): they are likely another session's, so ask rather than revert.
- There is no Python on this machine; script with bash, PowerShell or a single-file `java Foo.java`.

## The framework's rules, as they bite the demos

The processor turns these into compile errors, with good messages; knowing them first saves a round trip.

- **A message crossing a lane must be deeply immutable** (T2.4): records, primitives, strings, enums. A record holding
  a `Map` or `List` is refused, which is why `Scenario.Tuning` is a record of doubles and a bitmask and the fluid's
  readout lines travel as `Messages.Lines`. A `Feed` may cross: it is how a picture's feed reaches the window.
- **A topic's kind is its policy** (T4.1): `Topic.state(P.class)` keeps the newest only, right for samples (`Tune`,
  `Look`, `Next`, `Start`, `Report`); `Topic.edge(P.class)` delivers every one (`Step`, `Shown`). Parts send through a
  `Sender<P>` they take in their constructor, never the raw bus.
- **No application code runs on the main thread** (T7.1): no `@MainThread`, no `@BeforeFrame`, no `GuiApp`. The window
  is a `@View` (each demo's `Screen`), its told half `@Subscribe` methods, its asked half one static `@Draw` that sets
  `Drawn` numbers. Nothing is shared through `@Provides` between a lane and the window (T2.6); `KronoGui` is the
  host's, so each physics lane keeps its own clock on the framework's `Timer`.
- **A component sending its own message back to back is one chain**, which the bus stops as a loop at 64 hops; a
  step due at once is a 1 ns `Timer.after`, and a `Timer` refuses a zero wait.
- **Placement is declared, never written.** A component's lane is its `@Component(lane)`, and the generated wiring
  makes its inbox and runs it in that lane's tick; there is nothing to place by hand (`Placement` and `Placements`
  left vexelray-framework in its phase 4, and rulings 1 and 2 in its `components.md` closed the hand-written door). A
  component means generated wiring.
- **The generated `AppInfo` accepts only `@Setting` keys as flags.** The demo's settings are made from the scenarios
  at run time, so `Controls.asProperties` turns their flags into properties before the framework parses the command
  line. A new setting is added to `Controls.keys()`; one that is removed goes in `Controls.RETIRED`, so `forget` still
  clears it from an old settings file.
- **Widgets announce, they do not call back**: a button sends `Button.Pressed` at its address (`name(...)`), keys are
  `Keymap.action(...).sends(sender, message)`, a `Property` row shows a told value (`show`) and announces an edit
  (`Edits`). `children(...)` appends; `arrange(...)` replaces.

## Running and driving the demos

**All three demos are on 0.2** and in the default build: the fluid and the rigid bodies (ported 2026-11-17), and the
coupled one, a box in water (2026-11-18; `await reading.time exchanges`, `find reading.`, `R` lets it go again,
`SPACE`, close with `click 1257,16`). Its shoves are holds (2026-11-23): a kick as one begins, then a steady force while held, by `down @shove.dunk` … `up @shove.dunk` (`.toss`, `.left`, `.right`, `.twirl`, `.flip`, and `.air`, which lets air out of the floor under the box), or by `keydown`/`keyup` on `DOWN`, `UP`,
`LEFT`/`RIGHT`, `T`, `F` (a flip), `B` (air); its menus (shape, density, drop, turn, how hard the shoves are; the water's
particles and how it holds together) are not landmarked: pause, `click 1108,<y>` on one (330, 369, 408, 447, 486; 555, 594), `settle`, and the options
open 30 px below it, 24 px apart. Its times step unevenly, so `await reading.time 0.35 s` can miss to `20.35 s`; wait
on a prefix that a tenth of a second holds (`0.3`). From the root, once installed:

```bash
mvn -o -pl vexelray-sim-rigid/vexelray-sim-rigid-demo exec:exec -Dautomation=0
mvn -o -pl vexelray-sim-fluid/vexelray-sim-fluid-demo exec:exec -Dautomation=0
mvn -o -pl vexelray-sim-physics-demo exec:exec -Dautomation=0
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

- `await readout.time running` before anything else, since the first start is made on the physics lane; then
  `find readout.` reads every readout line at once (time, steps, world speed, drift, alarms), which says more than a
  screenshot. `shot <path>` takes the window; look at it.
- The scenario list's buttons are `@scenario.<enum name>` (`scenario.dam_break`, `scenario.dam_break_3d`), the
  transport is `@transport.reset`, `.pause`, `.step`. The view keys are `DIGIT_1` to `DIGIT_8`; `D` switches the 3D
  water between its surface and a flat picture.
- **After clicking a button, SPACE presses that button, not the pause shortcut.** Use the Pause button or another key.
- Close it with `click 1505,16` (the close box at the size it opens at here), which runs the shutdown order and logs
  `stopped: fluid-sim`; `target/logs/` (`target-linux/logs/` on Linux) has the log and the probe.
- Things worth reading off the readout when checking timing: `world at N%` (the physics lane's clock: 100% is real
  time, lower is the world slowed, by design) and `a step every N ms`.
