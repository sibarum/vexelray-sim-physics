# TODO

- [ ] **Namespaced buffers** in SupirVast's pass types (`dev.supirvast.vastir.pass`) and `PassRunner`, so two
      simulations' passes can be recorded into one sequence without their names colliding.
- [ ] **What the boundary contract and the floating box (2026-11-18) left.** Built: sim-core's `Solid` and `Load`;
      `Flip3.gridWithSolid` and `ParticleSimulation3.solid`/`load` on the fluid's side; `Boxes.EXTERNAL` and
      `BoxSimulation.load`/`solid` on the bodies'; `FloatingBoxTest` (`-Pphysics`, 25 s on the GPU), where a box at
      half the water's density settles a quarter of a cell deep of where Archimedes puts it, its lift 70.7 N against
      70.6 N. Left:
      - **The solid is the nodes inside it**, so its surface is where a node falls, and the box sits a quarter of a
        cell deep: at 40³, 6.5 mm of an 8 cm draft. A boundary at the box's true surface (each node's share of it
        covered, or the particles kept out at the advect) would take that out.
      - **The load is summed on the host**: three `n³` impulse buffers read back every exchange, and set to zero.
        A reduction on the device, to six numbers, would make the exchange cheap enough for every step.
      - **One solid, a box.** The `solid` buffer holds one; a ship is several, and spheres need their own inside.
      - **The coupling holds one body.** `Coupling` (vexelray-sim-physics-core, 2026-11-18) runs the exchange over
        `CoupledFluid` and `CoupledBodies`, met in -gui by `CoupledWater` and `CoupledBoxes`; it couples the one body
        it is given, as the fluid holds one solid. Its exchange is explicit: every millisecond held for a box half the
        water's density, and a lighter body may need it more often, or an implicit one.
      - **Nothing runs the coupling on a lane or shows it.** The demo needs a component that runs a `Coupling` and
        keeps both simulations' pictures in feeds, as each demo's `Physics` does for its own.
      - **Only the three-dimensional fluid takes a solid**; the two-dimensional `Flip` has none.
- [ ] **Static SDF geometry both simulations meet**, such as an endless tunnel system: a tiled layout (3D Truchet
      tiles or a gyroid) carved with fractal detail (a Menger sponge, inversion fractals, layered noise).
- [ ] **A body that holds fluid**, such as a potion bottle carried and swung: a closed patch of fluid (prop scale)
      whose walls are a moving body's. It needs the boundary contract and boundaries moved from outside, and then a
      choice: run the fluid in the bottle's own frame (with the frame's acceleration and turning as forces on it), or
      move the walls through a fluid fixed in the world. The fluid's weight and slosh go back to the bottle as force
      and torque.
- [ ] **The demo**: the pirate ship.
