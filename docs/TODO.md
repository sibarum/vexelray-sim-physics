# TODO

- [ ] **The fluid demo's port to 0.2**: vexelray-gui's
      [device-feed.md](../../vexelray-gui/docs/plans/device-feed.md) step 5, second half. **The rigid demo is ported
      (2026-11-17) and is the pattern**: its physics a component lent the compute queue and `Feeds`, keeping each step
      in a device-written feed through SupirVast's `Accelerator.borrow` and `borrowTimeline` (`RigidRunner`,
      `FeedKeeper`); its picture a technique reading the feed (`RigidTechnique`) in a `TechniqueView`; its window a
      `@View` (`Screen`) that binds each simulation's feed and sets the blend in `@Draw`; its clock the physics lane's own,
      on the framework's `Timer`; nothing shared, every crossing a message. vexelray-sim-rigid's `docs/TODO.md` lists
      what it left (the `@Source` the plan asks for, Kronometer's clock, the frame measured against step 0). The fluid
      demo is still out of the default build, in the root pom's `demos` profile (`mvn install -Pdemos` builds it, and
      fails), and moving it back into `vexelray-sim-fluid`'s `<modules>` is part of its port. It fails on
      `@MainThread`/`@BeforeFrame` drawing, the `GuiApp`, a raw `Atchung`, `Topic.of`, and `ShownRing`, `PhysicsNews`
      and the `Dilated` clock shared through `@Provides` (checked 2026-11-12). Once it is ported, sim-core-gui's
      `ShownRing`, `KeptSlots` and `AppCompute`'s drawing-queue half can go. Things the rigid port learnt the hard way:
      `children(...)` appends on 0.2 (`arrange` replaces); a button announces `Button.PRESSED` rather than calling back;
      keys are `Keymap.action(...).sends(...)`; a `Timer` refuses a zero wait; and while the world runs, `ottermate
      settle` never settles, so a script awaits a reading instead.
- [ ] **Namespaced buffers** in SupirVast's pass types (`dev.supirvast.vastir.pass`) and `PassRunner`, so two
      simulations' passes can be recorded into one sequence without their names colliding.
- [ ] **The boundary contract** in `vexelray-sim-core`: a solid as the fluid sees it, and the force and torque the
      fluid gives back. The fluid takes a boundary moved from outside, and the bodies take forces from outside.
- [ ] **One body in water**: a box that floats at the depth its density says, and settles. Judged against
      Archimedes, so it is a test before it is a picture.
- [ ] **Static SDF geometry both simulations meet**, such as an endless tunnel system: a tiled layout (3D Truchet
      tiles or a gyroid) carved with fractal detail (a Menger sponge, inversion fractals, layered noise).
- [ ] **A body that holds fluid**, such as a potion bottle carried and swung: a closed patch of fluid (prop scale)
      whose walls are a moving body's. It needs the boundary contract and boundaries moved from outside, and then a
      choice: run the fluid in the bottle's own frame (with the frame's acceleration and turning as forces on it), or
      move the walls through a fluid fixed in the world. The fluid's weight and slosh go back to the bottle as force
      and torque.
- [ ] **The demo**: the pirate ship.
