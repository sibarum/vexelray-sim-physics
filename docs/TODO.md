# TODO

- [ ] **The port to 0.2, rigid demo first**: vexelray-gui's
      [device-feed.md](../../vexelray-gui/docs/plans/device-feed.md) step 5. Its GPU route is built (steps 2 and 4a–4d,
      by 2026-11-15: `Feeds.buffers` makes slots a producer on the lent queue writes, and a `TechniqueView` binds them),
      and so is what the producer needs from SupirVast (2026-11-17): `Accelerator.borrow` runs kernels against a feed
      slot's `VkBuffer` and `Accelerator.borrowTimeline` signals the feed's timeline, both left to the feed to free.
      Still to build with it, in vexelray: `Drawn.blend` (device-feed open question 4). The stack is
      at `0.2.0-SNAPSHOT` since 2026-11-14, and **the two demos are out of the default build until then**: the root
      pom's `demos` profile holds them, `mvn install -Pdemos` builds them (and fails), and moving them back into
      `vexelray-sim-fluid`'s and `vexelray-sim-rigid`'s `<modules>` is part of the port. Everything but the two demos
      compiles; the demos fail on `@MainThread`/`@BeforeFrame` drawing, the `GuiApp`, a raw
      `Atchung`, `Topic.of`, and `ShownRing`, `PhysicsNews` and the `Dilated` clock shared through `@Provides`
      (checked 2026-11-12). The physics becomes a `@Source`, the views techniques, `ShownRing`/`KeptSlots`/`AppCompute`
      a device feed and a lent queue. sim-core-gui's `Dial` and `Pick` are already 0.2 `Property` rows (an id, told values,
      edits through `Edits`), so the panels that made them with a getter and a setter tell them values and hear
      `Inspector.EDITED` instead; `OrbitControl` and `FluidView3` take the wheel through `Seams.onWheel`.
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
