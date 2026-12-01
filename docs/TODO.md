# TODO

- [ ] **What the boundary contract and the floating box (2026-11-18) left.** Built: sim-core's `Solid` and `Load`;
      `Flip3.gridWithSolid` and `ParticleSimulation3.solid`/`load` on the fluid's side; `Boxes.EXTERNAL` and
      `BoxSimulation.load`/`solid` on the bodies'; `FloatingBoxTest` (`-Pphysics`, 25 s on the GPU), where a box at
      half the water's density settles 0.09 of a cell high of where Archimedes puts it, its lift equal to its weight
      (a quarter of a cell deep before the band outside the solid, 2026-11-29). Left:
      - **The solid's surface is half a node of band** (`Flip3.BAND`): wet nodes within it may not move toward the box.
        Half was the first tried, not tuned; where a node falls against the surface still moves the box by a fraction
        of a cell. Each node's share of the box covered would be the finer boundary.
      - **One solid, a box.** The `solid` buffer holds one; a ship is several, and spheres need their own inside.
      - **The coupling holds one body.** `Coupling` (vexelray-sim-physics-core, 2026-11-18) runs the exchange over
        `CoupledFluid` and `CoupledBodies`, met in -gui by `CoupledWater` and `CoupledBoxes`; it couples the one body
        it is given, as the fluid holds one solid. Its exchange is explicit: every millisecond held for a box half the
        water's density, and a lighter body may need it more often, or an implicit one.
      - **Only the three-dimensional fluid takes a solid**; the two-dimensional `Flip` has none.
- [ ] **What the coupled demo (vexelray-sim-physics-demo, 2026-11-18) left.** It runs a `ChainedCoupling` on a physics lane,
      water at 40³ and one box, and draws both in one `TechniqueView` with a depth buffer: `RigidTechnique` writes its
      depth in the march's convention (`RigidTechnique.depth`, `Picture.finish`), and `SurfaceTechnique` marches
      through the box picture's lens. The load is summed on the device (`Flip3.loadParts`, `loadSum`) and the box's
      state and load go through mapped buffers (`Boxes.report`, `Boxes.EXTERNAL`), which took a world step from
      160 ms to 37 ms. Left:
      - **The world runs at real time, with about 40% of a world step to spare** (2026-12-01). A world step is 9
        exchanges of 2 ms. Since 2026-11-30 the water is four particles a cell, where it was eight (`Physics.PPC`, seeded
        every other octant): at 40 nodes a world step went from 22.7 ms and 73% of real time to 11.5 to 13 ms and 91 to
        100%; the splash throws as much, and the box floats as near Archimedes. Fewer nodes instead (32, 74k particles
        at eight) lost the splash, which is the grid's to resolve. The menu's 48 nodes at four a cell (135k) is about
        what 40 at eight cost. Since 2026-12-01 the exchange stays on the device (`ChainedCoupling`): the water's sum of
        its load, a kernel handing it (and the held push) to the box's `EXTERNAL`, the box's step, and a kernel handing
        the box back to the water's `solid` are one submission, recorded once from both simulations' passes on a third
        accelerator of the same context (sim-core's `Recording`), and the host waits only once a world step, to keep the
        picture. A world step in the demo went from 11.0 to 11.9 ms to 9.3 to 10.2 ms, the world at 99 to 100% either
        way. `ExchangeCostTest` (`-Dexchange.cost=true`) times an exchange three ways on the same water: 1.09 ms through
        the host, 0.96 on the device, 0.83 for the water's five steps alone. What is left of the gap is the exchange's
        own dispatches, about fifteen short ones with a barrier each (the box's step is most of them), and the water's
        five steps being five submissions; recording those into the exchange too would need their sort and sizes, due
        every so many steps, in step with the exchange's five. `ChainedCouplingTest` holds the chain to `Coupling`
        through the host: the same drop, splash and held push agree to a tenth of a millimetre. The box on the CPU
        (`BoxSimulation.onCpu`, Truffle) was tried first as a cheaper half and is slower, 0.22 to 0.42 ms a step against
        0.15 on the GPU.
      - **The box sinks lower the longer it runs**: untouched, the default slab is 17.7 mm under Archimedes' height at
        12 s and 39 mm at 95 s, its lift equal to its weight all the while, so the water's surface is what falls (the
        water compressing, or losing particles). Less since the band (2026-11-29): +0.1 mm at 3 s and 13.4 mm under at
        16 s, against 14.0 and 22.7 mm before; after two dunks, 18.9 mm at 16 s against 42.2 mm. It still falls, so
        `J` likely drifts from how crowded the particles really are (walls put particles back by hand, as the solid
        once did, without touching their `J`).
      - **A box heavier than the water rests about 2 cm above the water's floor** (+21.7 mm at 6 s, lift equal to
        weight): the water under it, held by the solid's nodes, is not squeezed out, or only slowly.
      - **A box driven to the floor makes no jet over it** (seen 2026-11-29). Before the band, the slab lifted clear and
        dunked at 1.4 m/s stopped on the floor, the water ran out to the walls, a spike rose where the walls' waves met
        in the far corner, and nothing rose over the box: water its face overtook rode inside it, its `J` frozen. With
        the band (the grid lets that water out, and the water slides off the box) the same keys throw the box to 85 cm,
        not 52, it strikes at 4.8 m/s, and the plunge throws spray, piles the water high round the box and runs it back
        over; but still no jet from the middle, where the 30 cm slab is. A narrower body, or a finer grid, might show
        one; at 40³ a jet would be a cell or two across. **Keeping particles out at the advect was tried first
        (2026-11-29) and made it worse**: each particle that ended inside was put
        out through the nearest face that kept it inside the walls, its velocity into that face dropped. The dunk looked
        the same, and the box went 1.7 cm deeper. But the water lost more volume: the box was 32.9 mm under Archimedes
        untouched at 16 s against 22.7 mm, and 67.6 mm after two dunks against 42.2 mm. A likely cause, not shown: pressure
        comes from `J` alone, which a particle moved by hand keeps, so particles piled on the face take less room than
        they should. Lowering a pushed particle's `J` to what the grid's mass says (rest mass over the mass where it is)
        sealed the box onto the floor instead: no water under it, the water over it pressing it down at −225 N, its
        hydrostatic weight, for good. Water the grid cannot put back into a gap under a cell high is what the swallowed
        water had been hiding; the box's own floor lets it sit flush. The band works through velocities instead, so `J`
        follows. Whether a box flush on the floor can still seal there with it is not yet tried.
      - **The water holds a box pulled out of it hard**: a 1.8 m/s throw (the demo's shoves, 2026-11-20) is 0.17 m/s
        a tenth of a second later, and a spin of 8 rad/s about a plank's length dies by 7°. Some of that is added mass
        and drag; how much is the solid's nodes taking the water with them, as a no-slip wall, would want a test
        against a known added mass. The shoves are sized to show past it (`Screen.Shove`: a kick as a hold begins, then a steady push while held).
        Since the band (2026-11-29) the water outside slides along the box, and nothing rides inside it: a toss held
        0.4 s lifted the slab to 89 cm, tilting it 35°, and a push held as long ran it into the wall, tipped 42°. The
        toss (kick 0.8 m/s, push 10) and the pushes (0.4 m/s, 4) were made gentler for it (`Screen.Shove` says what
        each does now); the dunk, the twirl and the flip were left. Nothing yet measures the added mass the TODO asks
        about.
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
        demo's first view they are specks. Water thrown clear is drawn since 2026-11-29, as drops (`SprayTechnique`):
        the demo's water is made with particles of varying size and parcels of drops (`Sizes`), at a cost of 22.7 ms a
        world step against 21.3 (what is left of it, and how little these splashes throw, is in vexelray-sim-fluid's TODO).
      - **The settings panel scrolls** since the water's two rows: the light's is under the fold at the first size.
      - **In the suite, not yet released** (2026-11-30): vexelray-dist's `installer-suite.json`, `build.cmd` and
        `build.sh` list it in place of the fluid's and rigid bodies' demos, but there is no `apps/physics-sim` until
        the next deploy, and it has no Linux section. Its reachability metadata is the fluid demo's with its own main
        class, run and found enough but never recorded under the tracing agent. Its icon (`src/main/rc/physics-sim*.svg`)
        was drawn outside the suite's icon canvas: it is not on the canvas or in `vexelray-icons/apps/` yet.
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
