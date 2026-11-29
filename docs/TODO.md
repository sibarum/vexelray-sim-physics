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
      - **The world runs at about 80% of real time**, steadily (2026-11-20; it was 45 to 57%, and slowing as it ran). A
        world step is 9 exchanges of 2 ms, 2.33 ms each in the demo: five of the water's steps (about 142,000
        particles) and the device's sum of its load, 2.0 ms waited for; the box's step, 0.2 ms waited for. The water's
        step is 0.315 ms in a batch of thousands, but 0.37 ms waited for five at a time, the device idle between, and
        0.40 ms once the laptop GPU has clocked down under a minute of it: the same headless as in the demo, so neither
        the picture nor the compute queue the demo is lent costs anything measurable. Recording an exchange as one
        submission (namespaced buffers, above), the body's state and load passed on the device, would take the idle
        out; fewer particles a cell, as the fluid demo's control has it, would halve the water's share.
      - **The box sinks lower the longer it runs**: untouched, the default slab is 17.7 mm under Archimedes' height at
        12 s and 39 mm at 95 s, its lift equal to its weight all the while, so the water's surface is what falls (the
        water compressing, or losing particles). `FloatingBoxTest`'s quarter cell is the first seconds only.
      - **A box heavier than the water rests about 2 cm above the water's floor** (+21.7 mm at 6 s, lift equal to
        weight): the water under it, held by the solid's nodes, is not squeezed out, or only slowly.
      - **The water holds a box pulled out of it hard**: a 1.8 m/s throw (the demo's shoves, 2026-11-20) is 0.17 m/s
        a tenth of a second later, and a spin of 8 rad/s about a plank's length dies by 7°. Some of that is added mass
        and drag; how much is the solid's nodes taking the water with them, as a no-slip wall, would want a test
        against a known added mass. The shoves are sized to show past it (`Screen.Shove`: a kick as a hold begins, then a steady push while held).
      - **The water looks thick** (2026-11-20). Two causes found, each now a choice in the demo:
        - *It held together as if its surface tension were strong*: `J·p = B·(1 − J)` pulls a stretched particle back as
          hard as a squeezed one pushes. `Flip3.params`' `cohesion` keeps a share of that pull; the demo keeps 10%. A
          cube dropped from 35 cm lands on 206 N of water fully held and 60 N with none; but less pull leaves the water
          lower after a splash (the box 7.8, 10.3 and 13.9 mm under at 6 s, fully, 10% and none), as a stretched
          particle has nothing bringing its `J` back. A `J` let go toward rest where it is stretched might keep both.
        - *The grid is coarse*: at 40 nodes a cell is 2.56 cm. At 64 the ripples sharpen and the cube plunges 6 cm
          deeper, but a world step is 105 ms, 16% of real time.
        Bubbles are drawn since 2026-11-23: air the water traps
        where it strikes itself, rising, floating and gathering into clumps (`Bubbles`, `BubbleTechnique`; what they
        still lack is in vexelray-sim-fluid's TODO). At their real sizes, 1 to 12 mm, they show from up close; from the
        demo's first view they are specks.
      - **The settings panel scrolls** since the water's two rows: the light's is under the fold at the first size.
      - **Built and installed locally, not shipped** (2026-11-29): `-Pnative-release` makes `physics-sim.exe` and
        `installer.json` (in vexelray-sim-physics-demo) describes its install, which has been installed on this machine
        from a locally served installer. vexelray-dist does not know it yet: no `apps/physics-sim`, no release, and
        `local-apps.ps1` takes only its suite's members. Its icon is the fluid demo's, as the suite's icon canvas has
        none for it, and its reachability metadata is the fluid demo's with its own main class, run and found
        enough but never recorded under the tracing agent.
      - **The box's picture does not blend between steps**: its `alpha` param stays at zero, a millisecond behind,
        which shows nothing at 60 Hz but would at a slower exchange. The water's trace of it
        (`RigidTechnique.surroundings`) shows each box where its step started for the same reason; a blend there would
        need `alpha` pushed to the water's shader as well.
- [ ] **What the water seeing the box (2026-11-19) left.** The water's reflected and refracted rays trace the box's
      picture (`SurfaceTechnique.Surroundings`). Left, roughly in order of what it would add:
      - **The box's sky light under the water is one number.** What the box's picture gives a face from everywhere is
        dimmed by the water between it and the sun, as though the sky's light came the sun's way. (Its shadows, on the
        floor, the walls and the water, are sharp because the sun is: half a degree across, its penumbra from a box a few
        centimetres up is about a millimetre at the floor, under a texel. The picture's own sun disc is drawn larger.)
      - **The box's light under the water is faint and coarse.** The photons that meet the box land on its faces
        (`Caustics`, 32² texels a face) and the water's shader relights what its refracted ray sees of the box with
        them, against the box picture's own light (`Surroundings.ambient`). It shows little here: the sun is high, so the
        sides take it at a glancing angle, and the box is only about 8 cm under. A face's map is about 1 cm a texel on
        this box. The relighting takes the box picture's colour as albedo times light in display values, which is that
        picture's model but not a linear one.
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
