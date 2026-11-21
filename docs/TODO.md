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
      - **One solid, a box.** The `solid` buffer holds one; a ship is several, and spheres need their own inside.
      - **The coupling holds one body.** `Coupling` (vexelray-sim-physics-core, 2026-11-18) runs the exchange over
        `CoupledFluid` and `CoupledBodies`, met in -gui by `CoupledWater` and `CoupledBoxes`; it couples the one body
        it is given, as the fluid holds one solid. Its exchange is explicit: every millisecond held for a box half the
        water's density, and a lighter body may need it more often, or an implicit one.
      - **Only the three-dimensional fluid takes a solid**; the two-dimensional `Flip` has none.
- [ ] **What the coupled demo (vexelray-sim-physics-demo, 2026-11-18) left.** It runs a `Coupling` on a physics lane,
      water at 40³ and one box, and draws both in one `TechniqueView` with a depth buffer: `RigidTechnique` writes its
      depth in the march's convention (`RigidTechnique.depth`, `Picture.finish`), and `SurfaceTechnique` marches
      through the box picture's lens. The load is summed on the device (`Flip3.loadParts`, `loadSum`) and the box's
      state and load go through mapped buffers (`Boxes.report`, `Boxes.EXTERNAL`), which took a world step from
      160 ms to 37 ms. Left:
      - **The world runs at 45% of real time.** A world step is 14 exchanges, each two or three of the water's steps
        (about 142,000 particles), the device's sum, and a step of the box, each a submission waited for. Recording an
        exchange as one submission (namespaced buffers, above), or exchanging every 2 ms if that holds, would close
        much of the rest; fewer particles a cell, as the fluid demo's control has it, the remainder.
      - **No native image and no installer**: vexelray-dist ships the fluid and rigid demos, not this one.
      - **The box's picture does not blend between steps**: its `alpha` param stays at zero, a millisecond behind,
        which shows nothing at 60 Hz but would at a slower exchange. The water's trace of it
        (`RigidTechnique.surroundings`) shows each box where its step started for the same reason; a blend there would
        need `alpha` pushed to the water's shader as well.
- [ ] **What the water seeing the box (2026-11-19) left.** The water's reflected and refracted rays trace the box's
      picture (`SurfaceTechnique.Surroundings`). Left, roughly in order of what it would add:
      - **The box's shadow is hard and partial.** On the floor (`Caustics`) and the water's surface (a ray toward the
        sun) it is the sun's disc taken as a point, so its edge is sharp; and the pool's walls and the box's own faces
        are not shadowed by it. The box under the water is dimmed by the water between it and the sun as one number
        for its whole colour, its sky light taken as coming the sun's way.
      - **The box's light under the water is faint and coarse.** The photons that meet the box land on its faces
        (`Caustics`, 32² texels a face) and the water's shader relights what its refracted ray sees of the box with
        them, against the box picture's own light (`Surroundings.ambient`). It shows little here: the sun is high, so the
        sides take it at a glancing angle, and the box is only about 8 cm under. A face's map is about 1 cm a texel on
        this box. The relighting takes the box picture's colour as albedo times light in display values, which is that
        picture's model but not a linear one.
      - **Rainbow stripes on the floor near the near wall** show in some views right after the box drops: not yet
        looked into, and they may be older than the light on the box.
      - **The surface's normals carry the 40³ grid's grain**, which the refracted floor shows as a wobble finer than the
        waves, and which the floor's light shows too, as a faint pattern on still water that changes every step.
        Sampling the grid tricubically, or blurring the mass once before both the march and `Caustics`, would smooth
        both alike.
      - **One bend.** The refracted ray is not bent again where it leaves the water (a thin sheet, a wall seen from
        outside), and is never reflected back inside it.
      - **The water's absorption is per unit of the march, not per metre**: `CLEAR_ABSORB` is tuned by eye for a tank
        a metre across, and a larger tank would look as clear as this one. `Caustics` takes it per node from the same
        constant.
- [ ] **Static SDF geometry both simulations meet**, such as an endless tunnel system: a tiled layout (3D Truchet
      tiles or a gyroid) carved with fractal detail (a Menger sponge, inversion fractals, layered noise).
- [ ] **A body that holds fluid**, such as a potion bottle carried and swung: a closed patch of fluid (prop scale)
      whose walls are a moving body's. It needs the boundary contract and boundaries moved from outside, and then a
      choice: run the fluid in the bottle's own frame (with the frame's acceleration and turning as forces on it), or
      move the walls through a fluid fixed in the world. The fluid's weight and slosh go back to the bottle as force
      and torque.
- [ ] **The demo**: the pirate ship.
