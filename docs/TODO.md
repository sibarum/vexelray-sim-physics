# TODO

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
