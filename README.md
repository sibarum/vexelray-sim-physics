# vexelray-sim-physics

Physics for VexelRay, and **the front door to its simulations**. An application that wants physics depends on this.

It holds every simulation on the stack, each in a folder of its own, and the coupling between them: bodies feel
buoyancy and drag, and the fluid feels the bodies as moving boundaries, both in one step. The simulations are written
in SupirVast IR, so one source runs on the GPU and the CPU.

| Folder | What it is |
| --- | --- |
| [vexelray-sim-core](vexelray-sim-core) | What every simulation shares: the kernel body, a step as data, the clock; on the stack, the lent compute queue, the ring of finished steps, the camera and the panel's rows. Infrastructure, never technique. |
| [vexelray-sim-fluid](vexelray-sim-fluid) | The fluid solver and its experiments: shallow water, FLIP, two-fluid MLS-MPM in 2D and 3D, heat, surface tension, slime. Its demo is **Fluid Sim**. |
| [vexelray-sim-rigid](vexelray-sim-rigid) | The rigid-body solver and its experiments: spheres and boxes, XPBD and Gauss–Seidel contact, friction, a grid broad phase. Its demo is **Rigid Sim**. |
| `vexelray-sim-physics-core` | The coupling kernels, in SupirVast IR, and the passes of both simulations and the coupling ordered into one step. No engine, no window. |
| `vexelray-sim-physics-gui` | The coupled step on the stack: one runner over both simulations' resident buffers. |
| `vexelray-sim-physics-demo` | The two coupled on screen: a box in water, the water's surface and the box drawn in one picture. Its native build is **Physics Sim**. |

The fluid and the rigid bodies do not know about each other: neither depends on the other, and the build would refuse
it. Each folder has its own README, `docs/architecture.md` and `docs/TODO.md`, and each was a repository of its own
until 2026-11-12, whose history came with it. [docs/](docs) here is the coupling's.

**Try it:** Fluid Sim and Rigid Sim install on Windows with the other VexelRay applications, from
[sibarum.github.io](https://sibarum.github.io/).

## Status

The two simulations are built and measured; their READMEs say how far. **The coupling runs, for one box.** The
boundary contract is in sim-core (`Solid` and `Load`); the three-dimensional fluid takes a solid moved from outside and
gives back its load, and the bodies take that load. `Coupling` in vexelray-sim-physics-core runs the exchange over
`CoupledFluid` and `CoupledBodies`, which -gui meets with `CoupledWater` and `CoupledBoxes`. `FloatingBoxTest`
(`-Pphysics`) floats a box at half the water's density within a fraction of a cell of where Archimedes puts it. The
coupled demo runs the same exchange kept on the device: `ChainedCoupling` in -gui records the water's sum of its load,
the box's step and two kernels of its own that hand each to the other as one submission, which `ChainedCouplingTest`
holds to `Coupling`. What is left, among it more than one solid and a two-dimensional fluid that takes one, is in
[docs/TODO.md](docs/TODO.md). [docs/architecture.md](docs/architecture.md)
says why it is shaped this way.

## Running

The stack's other repositories must be installed to the local Maven repository first: `supirvast`, `vexelray`,
`kronometer`, `tactroller`, `atchung`, `vexelray-gui`, `vexelray-framework`, `vexelray-codec`.

```bash
mvn install
```

Builds everything here and runs the tests that take seconds. Tests that run seconds of simulated time and judge what
happened run only with `-Pphysics`.

All three demos are on the 0.2 stack (the fluid and rigid ones ported 2026-11-17, vexelray-gui's
[device-feed.md](../vexelray-gui/docs/plans/device-feed.md) step 5; the coupled one written on it 2026-11-18): their
pictures are made on the GPU and drawn where they are. `mvn install` builds them.

```bash
mvn -pl vexelray-sim-fluid/vexelray-sim-fluid-demo exec:exec
```

```bash
mvn -pl vexelray-sim-rigid/vexelray-sim-rigid-demo exec:exec
```

```bash
mvn -pl vexelray-sim-physics-demo exec:exec
```

Open the three demos. Physics Sim is the one the VexelRay suite ships (optional, Windows only): `-Pnative-release`
builds `physics-sim.exe`, its `installer.json` describes its install, and vexelray-dist's suite lists it in place of
the fluid's and the rigid bodies' demos, which are no longer offered.

Its icon is a box riding the water, in the fluid demo's blue and the rigid demo's orange: `physics-sim.svg` in
`vexelray-sim-physics-demo/src/main/rc`, with its light, second-window (`-window`) and hidden-window (`-background`,
redrawn at 16 and 24 px) variants beside it. The build makes every `.ico` from them (the icon plugin's pair goal), so
none is committed: the window wears `/physics-sim.ico` (`@VexelApp(icon = PhysicsDemo.ICON)`), `physics-sim.rc` links
the same file into the executable with a version resource naming it Physics Sim, and About condenses its art pair. It
was drawn here rather than on the suite's icon canvas, so `vexelray-icons` has no copy yet.
