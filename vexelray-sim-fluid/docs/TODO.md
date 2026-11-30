# TODO

Work on this simulator that is known about and not done.

Keep an entry short enough that it does not need editing, and delete it when it is done rather than
ticking it. An entry whose fix belongs in a sibling repo says which one; the ones under **Upstream**
cannot be fixed from here at all.

## Next

- [ ] **What the pool and its light (2026-11-19) left.** `WaterShading` lines the grid's box with tiles and lights the
      floor from `Caustics`, traced from the sun through each step's surface. Left:
      - **The walls' light is coarse** (`Caustics.WALL_MAP`, 64² a wall over its whole height, about 1.5 cm a texel on a
        metre's tank), and the half of each wall's map above the water is never lit; a map of the wetted band only would
        be twice as fine for nothing.
      - **The surface is a height a column**, the topmost crossing of half of rest: an overhang, a plunging front or a
        drop above the water takes its column's light from the wrong place. Right for a pool and a floating box, not for
        the dam break's front.
      - **Only water with a solid sorts its particles** (`Flip3Step#sort`, every 256 steps), which keeps its step from
        slowing a fifth as the particles stir out of order. The fluid demo's 3D run uses the level of detail, which keeps
        state by slot, so it does not sort; the level of detail would have to move with the particles for it to.
      - **The grid is smoothed once for the picture and the light** (`Caustics.gridKernel`, a 3 × 3 × 3 binomial inside
        the walls), which took the particles' grain out of the normals: still water's floor light from 10% uneven to
        4%. It rounds the water's edges by about a node and thins a sheet one node thick toward the iso level; the dam
        break's thin spread still shows whole at 40³, but a finer splash would lose its finest drops. It runs only where
        `Caustics` does, which every 3D picture of the demos is.
      - **Bubbles** (`Bubbles`, `BubbleTechnique`, 2026-11-23): air entrained where a
        surface particle plunges down through it faster than `Bubbles.SLOW`, a log-normal of radii, rising at Stokes's and Mendelson's
        terminal speed with the grid's flow, floating on the smoothed surface, drawn together by the capillary pull
        (`F = 2πσ q₁q₂ K₁(d/ℓc)/ℓc`), kept only touching by a contact solve, gathering into clumps, climbing the
        meniscus where the water wets the walls and the box's sides, merging where they touch, and bursting at a rate
        that goes as their area (2026-11-23). Held by `BubblesTest`. Left:
        - *Clumps sort only weakly.* The contacts are solved at the speed's level (`Bubbles.contact`), so a large bubble
          pulled in shoves small ones aside and a clump's forces sum to nothing; but after 20 s the larger half of a
          clump sits 0.93 to 0.98 as far from its middle as the smaller, pooled over three strewings, and one strewing
          can come out anywhere from 0.86 to 1.08 (`BubblesTest` prints it and does not hold it). The 0.85 to 0.93 first
          reported (2026-11-23) was one strewing that happened to sort well. More rounds a step do not help: twice as
          many settle the overlaps better and merge the clumps into two or three, which sort no better. So what limits
          it is the model, not the solve: the overstated pull below, or the water's flow shearing a
          raft, which a still pool in a test has none of.
        - *What the bubbles cost*: four rounds a step, each one walk of the cells (the pull, which lists each bubble's
          contacts, up to `Bubbles.MOST_CONTACTS`), 16 contact passes and 12 clean-up passes over those lists. A run of
          the light is 0.7 ms with none floating, 1.35 ms with 3,000 and 3.1 ms with 12,000 (`whatTheBubblesCost`, with
          `-Dbubbles.bench=true`; walking the cells every pass, 4.0 and 17.4 ms). In the demo a world step is 21 to 23
          ms, the world 75 to 77% of real time, against about 78% without bubbles. Most of what is left is passes over
          all 16,384 slots with most empty: supirvast has no indirect dispatch to size them to the floating ones.
        - *A large bubble's pull is overstated*: the meniscus `q = R³/3ℓc²` holds only below the capillary length, and at
          7 mm says 1.5 cm deep. The pull is held to `Bubbles.STRIDE` of a radius a pass, which hides most of it.
        - *Merging is all at once*: two bubbles that merge are one at the step they do, the larger where their air was;
          a real pair's film thins visibly first, and the merged bubble rings as it settles. The burst leaves no droplets.
        - *Overlaps up to about a fourteenth of a pair's reach are left* (`BubblesTest` allows 15%): a small bubble pressed a
          little flat between large ones.
        - *Air under the box is held against it one bubble at a time* (2026-11-23): a rising bubble the box takes in is put
          back out along its nearest face, so under a tilted underside it slides up and out at the high edge. Bubbles
          under it do not push each other there or merge into a pocket of trapped air, and the box does not feel them.
        - *Bubbles under the water are bent at one point each* (`BubbleTechnique.bent`): the sight line to a bubble's
          centre is bent where it crosses the water's face, the surface (its heights, waves and all) or the flat floor or
          side seen from below or beside, and the whole disc is drawn there at its own size. The march bends every pixel,
          so a bubble seen across a wave's crest is not split or stretched as the box is, the faces are flat where the
          march's are rounded at the pool's edges, and the tint is one colour whatever the depth (`UNDER_TINT`). It is
          hidden whole when the box is on either leg of its sight line, tested at its centre. The march tracing the
          bubbles through its own refracted rays would be the true picture.
        - *Some bubbles burst as they reach the surface* (`Bubbles.ARRIVE`, half at the median radius, more for larger),
          a guess at the film's thinness as it first breaks through; the rest float.
        - *The walls and the box are wetted alike*, at glass's 30° (`Bubbles.CONTACT_ANGLE`), so bubbles climb to both. A
          waxed or plastic box (90° or more) would push them off instead; the angle would be the solid's to say.
        - *How much air is entrained, and how soon bubbles merge, are tunings* (`RATE`, `SLOW`, `BAND`, `MERGE_TIME`), as
          in the paper the model is from: set by eye (2026-11-23) so a spun box traps next to none, being water sliding
          along the surface, and a toss leaves a few dozen (`RATE` 150, `SLOW` 0.2 m/s downward, `MERGE_TIME` 2 s). The
          plunge is read from the particles' downward speed, which the grid smears, so it reads slower than it falls.
        - *Bursting is a little slow against its rate*: 931 of 1,156 left after 3 s where the rate says 917, the large
          ones likewise (`floatingBubblesBurstAtARateThatGoesAsTheirArea`). The dice are an integer hash, not a good
          generator; it is about 1.5%.
        - *The water does not feel them*, and they are not in the light, its reflections, or the floor's caustics.
        - *Only the coupled demo draws them.* The fluid demo's 3D run (`BoxRun`) would need `caustics(..., Bubbles.CAP)`,
          the bubbles in its `Grid`, and a `BubbleTechnique` in its view.
      - **Thrown water: particles of varying size, parcels of drops, and the drops drawn**, in the coupled demo since
        2026-11-29 (the fog went 2026-11-25, the drops before it: particles thrown clear were too light on the grid to
        reach the surface's half of rest, so they vanished).
        **Particles of varying size** (2026-11-25; `Sizes`, `Flip3Step`'s `sizes`,
        `ParticleSimulation3.prepareWithSolid(..., true)`, a call every `SIZES_EVERY` = 32 steps, 16 until 2026-11-30): stirred water
        (`|D|`, the symmetric part of `C`, over `split`) halves into a free slot, down to the smallest. Calm water that is
        not whole pairs off within a node (`Sizes.NEAR`): a pair that fits under the largest merges, else the lighter
        makes the heavier whole and keeps the rest (2026-11-29; evening the two out, as at first, left about 3% part-sized
        for good and spread it through calm water). Mass, momentum, the centre of mass and `Σ m·J` are kept on every call
        (`SizesTest`, CPU and GPU). `SplashSizesTest` (`-Pphysics`): still water's `|D|` stays under 2/s, a box dropped
        from 35 cm stirs it to 10–19/s; at a split of 8/s and calm under 3/s the impact splits 153k particles to 225k
        within 0.1 s, most straight to an eighth, and they are back to 153.6k by 0.8 s and 153,517 at 4 s (278 not
        whole), with the mass exact.
        **Parcels** (2026-11-25, `Sizes.withParcels`, `Sizes.fly`): water thrown clear (grid mass under `thin` of rest,
        or under `fine` once broken to the smallest) becomes one slot standing for many drops of `Breakup.dropRadius`,
        its mass in `pm` and its `m` zero, so the step skips it. It flies with gravity and Schiller–Naumann drag at its
        drops' radius, spreads, splits in two past `widest`, and lands as water in the grid's water (`land`), at a wall,
        or against the solid. Never thrown within `Sizes.WALL_MARGIN` of a wall or of the solid (the solid since
        2026-11-30), where the grid holds less. `SizesTest` holds the flight, the drag (0.1 mm drops lose a third of 5 m/s in 16 ms,
        2 mm keep 99%), the landing and a parcel's split. In the splash (thin 0.15, fine 0.45, land 0.6, the demo's 10%
        cohesion) up to 32 parcels fly at once, around 0.3 s, and all have landed by 0.8 s, with the mass exact. Before
        the solid's margin it was 1,233 at most, nearly all water against the box's faces taken for thrown, landing on the
        face and thrown again a call later: drops that clung to the box and flickered (`SplashSizesTest` now holds that
        under one a census is against the box; it was 41.8).
        **Drawn** (2026-11-29, `Spray`, `SprayTechnique`, `ParticleSimulation3.caustics(..., bubbles, spray)`): each
        time the light is worked out the parcels flying are gathered into the feed after the bubbles (`Spray.CAP` =
        2048), and each is drawn as up to 24 of its drops strewn through its spread, each at its own radius or at least
        0.7 of a pixel, fainter by the share of the pixel it covers, a pale bead against the sky with the sun's glint.
        `SprayTest` holds the gathering. The coupled demo makes its water so (twice the slots, `Physics`' `SPLIT` to
        `WIDEST`). Left:
        - *What it costs the coupled demo*: 22.7 ms a world step against 21.3 with the passes not run (world at 73%
          against 77%, at 6 s; drawing the drops costs nothing measurable), calling them every 32 steps since 2026-11-30
          (every 16 it was 24.0). At 32 the splash splits less at its peak (197k particles against 225k at 0.3 s, about
          1,200 parcels flying against 1,516, most of them the box's, above) and is whole again as soon, by 0.8 s. The search for partners is two passes
          since 2026-11-30, a cell to an invocation and then a fold (`chooseCells`, `chooseBest`), where it was one walk
          of 27 cells' lists, a chain of dependent loads: in the demo the first round's search went from about 0.19 ms to
          0.08. What is left is the passes themselves, about 17 a call (four rounds of three), each a few hundredths of a
          millisecond however little it does. Merging a round's two choosing passes into one, by workgroup memory, was
          tried (2026-11-30): 0.06–0.08 ms a round against 0.12 in `SizesBenchTest`, but nothing the demo shows, run to run
          drifting 2 ms, and it needed 32 invocations a candidate, so a cap of 16,384; not kept. Fewer rounds were tried
          too (2026-11-30): 2 and 1 cost the demo no less than 4 (23.0–23.4 and 22.7–24.2 ms against 21.3–23.0), since a
          round after one that paired nothing does nothing already, and they recover more slowly (2: a tenth of a second
          later at the splash; 1: about a second later, and `SizesTest` left 102 of 512 part-sized against 29); 4 kept.
          What is left is near the run-to-run drift. `SplashSizesTest` prints how many look: about 9,000 at most. At most
          `Sizes.LOOKING` = 65,536 candidates look in a round; the rest wait a call. (Before 2026-11-30 it was 32 ms:
          part-sized particles searching at every call, then rounds repeating with nothing changed.)
        - *The demo's splashes throw little*: a few dozen parcels at the box's landing (32 at most in `SplashSizesTest`),
          close over the water round it, none within a node and a half of the box. The drops show as fine pale specks
          among the bubbles. A harder drop, or the shoves at 4 or 8 times, throws more. Water running up the box's face
          and thrown off its top edge is not thrown until it is clear of the margin.
        - *Pieces more than a node from any other stay part-sized* while the water around them is still (`SizesTest`:
          29 of 512 in a still lattice), and look for partners at every call; listed (`sizeCandidates`), so it is cheap.
        - *Thrown clear is judged by the grid's mass alone*: at `thin` alone (0.15) this splash throws nothing, since its
          split water stays in sheets; `fine` is what finds it. Ihmsen's neighbour count, or the particle's motion away
          from the surface, would say "thrown" more surely.
        - *The drops are mostly rain's largest* (4.5 mm): the splash's water moves at a third of a metre a second, which
          breaks no finer. A real box drop throws finer spray at the edges than a 2.56 cm grid resolves.
        - *Parcels' drops part by a guessed rate* (`spread`, 0.05 of the distance flown): not from the breakup.
        - *The drops are not in the light*: they cast no shadow and are not seen in the water's reflections, and a drop
          does not refract what is behind it, only tints it.
        - *Not in the fluid demo*: its 3D run (`BoxRun`) would need sizes, the slots, and bubbles before spray.
        - *Not with `Plastic3` or the level of detail* (`Flip3Step` refuses the first; the second keeps slots by group).
        - *Objects carving their volume* from the water is set aside until this works.
      - **The columns at the walls and under a solid are filled, not found.** Their crossing is the grid's (less mass
        beside a wall, so a groove a node and a half deep) or the solid's underside, either of which focused light into
        stripes; `Caustics` fills them from the water further in (`fillKernel`, about half the grid's width of passes).
        A real meniscus or the water drawn down beside a moving body is lost with them, and the passes would want a
        smarter fill (a distance field, or one pass at a coarser grid) on a grid much larger than 40³.
      - **The light is blurred by the 256² map**, about 4 mm a texel on a metre's tank, and its lines by the 3 × 3
        smoothing of the height; ripples shorter than about three nodes do not focus. The pattern is that of the waves
        the grid has, which at 40³ are a few centimetres and longer.

- [ ] **What the 0.2 port (2026-11-17) left.** The demo runs on 0.2 as the rigid one does: `Physics` a component lent
      the compute queue and `Feeds`, each picture kept in a device-written feed (`FeedKeeper`), `SurfaceTechnique` and
      `FieldTechnique` drawing them, `Screen` a `@View`, the world's clock the lane's own. Left:
      - **The flat picture is not blended between steps any more.** 0.1 lerped the two newest host pictures by the
        clock's phase; a feed slot holds one step. Keeping the step before in the slot too (ten planes) and lerping in
        `FieldShader` by a param would bring it back, as `RigidTechnique` does for its bodies.
      - **A new start no longer fades in over the last picture.** 0.1 blended the old picture into the new start's
        first for a quarter second; the feed of the new start's grid replaces the old at once when its size changes.
      - **The panel runs on a 50 ms beat** (`Screen.beat`), because it asks the controls what applies rather than being
        told: the editors, keys and buttons change `Controls`, and the beat reads it back and tells physics. A panel
        told by each change (as the rigid demo's `Inspector` is) would need no beat.
      - **The frame time is gone from the panel** ("Frame time", "Drawing it"): the host draws, and the window has no
        hook in the frame on 0.2. vexelray-gui's probe has the frames; reading them back for the panel would be a
        framework feature.
      - **The square picture is gone**: 0.1 sized the picture to the largest square the body allows through
        `gui.onResize`, which a `@View` may not use on 0.2 (it is `Seams`'). The pane fills the room, and a flat
        picture's cells are no longer square.
      - **Shared pieces**: `Look` is sim-core-gui's `DemoLook`. Whatever of `Controls`, `ControlPanel`, `Dock`,
        `Sidebar`, `Readout` and `Metrics` turns out to be the same as the rigid demo's `Controls`, `Panel` and
        `Readings` goes to sim-core-gui.
      - **The physics is a component, not a `@Source`, and the clock is not Kronometer's**, as in the rigid demo; its
        TODO says why.

- [ ] **The 3D flat picture costs the world its pace.** Drawn flat, a 3D scenario reads the whole `n³` grid back
      after every world step to integrate or slice it on the host: at 40³ that took the default dam break from 100%
      to 93% of real time. The surface needs no readback (the readings are read every sixth step). Integrating or
      slicing on the device, into an `n²` buffer, would make the flat picture as cheap.

- [ ] **Each setting's flag is turned into a property before the framework reads the command line**
      (`Controls.asProperties`). The demo's settings are made from the scenarios at run time, more than `@Setting`
      parameters could name, and the generated wiring's `AppInfo` lists only those, so the framework would refuse
      `--speed=4` as unknown. A way for a `@VexelApp` to add keys it accepts (vexelray-framework) would let the
      flags through as themselves.

- [ ] **The native image has not been rebuilt since the wiring was generated and physics moved to a lane.** The
      metadata under `META-INF/native-image/` was recorded against the hand-written wiring. Build `-Pnative`, run it
      through every scenario, and record again if it fails.

- [ ] **The flux is computed twice per face.** Each cell computes all four of its faces, so every interior
      face is computed by both cells that share it. Correct and conservative, and half wasted. A face pass
      writing fluxes, then a cell pass differencing them, is the obvious split — worth it once a profile
      says the step is compute-bound rather than memory-bound, which at first order it may not be. *Checked
      and ruled out as a conservation problem:* on a 96² hump for 400 steps at Courant 0.45, the CPU and GPU
      drift identically (−3.5e-8), so the two copies' differently fused multiply-adds do not break the
      telescoping; at 0.9 both drift (8e-4 CPU, 2.5e-3 GPU) and the drift tracks the clamp count on both.

- [ ] **A small drift at Courant 0.9 with nothing clamped.** The demo's gentler hump drifted 5.6e-7 by 3 s at
      0.9 with zero clamped or negative cells, against ~1e-8 at 0.45. Rounding grows with the step, but not
      obviously by this much. Unexplained and small; worth a look when the scheme is next touched.

- [ ] **Two keys in quick succession lost one.** Driving the demo, `key N` twice in a row advanced the scenario
      once; with an `await` between them, twice. Either the automation's press-release is too quick for the
      shortcut path, or shortcuts drop a press that arrives before the previous one's release is handled.
      *Likely found, here:* shortcut commands run on a cached thread pool, and `Controls.nextScenario` was
      an unsynchronized read-modify-write, so two concurrent presses could advance once. Now synchronized;
      delete this entry once the double `key N` is seen to advance twice. *Seen again since, 2026-09-25:*
      `key SPACE`, `key PERIOD`, `key SPACE`, `key R` sent back to back left the demo paused, so a press was
      still lost (or the step or reset re-paused it; not isolated). With an `await` between keys, never.
      *A cause for SPACE, 2026-10-09:* after a click on a scenario in the list, SPACE never paused, with or without
      `settle` between keys, while `=` and `-` were taken: the clicked button has focus, and SPACE presses it rather
      than reaching the shortcut. The Pause button worked. Whether a focused button should swallow a shortcut is
      vexelray-gui's question; the demo could also give SPACE back to the view after a click.

- [ ] **The debug view's box is a fixed 720 dp and its target a fixed 1024 px.** Square and legible, but it
      neither fills a larger window nor re-mints the target to the box's real pixels, so cells are
      resampled rather than crisp. `GuiApp.viewport` documents the re-mint pattern.

## Later

- [ ] **Sparse fluid for slime and effects: an idea, not started.** The 3D grid stored as small bricks that exist
      only near fluid, one pool shared by every blob, bricks that sleep when still, and slime as a yield-stress
      material. The plan and the first experiment are in [sparse-fluid.md](sparse-fluid.md).

- [ ] **Slime is built in 3D only, and not with everything.** `Plastic3` (a stress a particle, elastic to a yield, then
      Bingham), a `kind` a particle picking its row of a table of four materials (water is a row of zeros), and the
      "Slime" and "Slime blobs" scenarios work and are tested (`Plastic3Test`: slime and water in one step, each keeping
      its own material; two touching soft blobs pulled into one by tension, firm ones staying two). Not done: the level
      of detail moves mass between slots but leaves their stress where it was, so a slot that joins keeps a stale one (it
      should take the givers' mass-weighted mean, as it does `C` and `J`); the demo's scenarios use one kind, and the
      flat and surface pictures cannot tell kinds apart; the shear wave costs steps (61 a world step at 40³, the world
      at 70% while the ball splats); the knobs' units are approximate (in the test, a firmness of 18 cells comes to a
      heap of 10.7). Next, in order: a tension per kind, so two slimes can refuse to combine (each kind its own colour
      field and surface); slime that sticks to walls; a hose in 3D; and washing slime off with it. Something to throw
      blobs at is for after.

- [ ] **Second order.** The first kernel is first-order: Ritter's L1 error goes 1.28% → 0.80% from 200 to
      400 cells. A MUSCL reconstruction with a limiter sharpens fronts at the same resolution, and is the
      first change that is a *second scheme* — the point at which the discretisation level of the tower
      earns its place ([architecture.md](architecture.md#built-from-the-bottom-up-with-the-output-written-by-hand-first)).

- [ ] **Two fluids stirred finer than a cell do not unmix.** In the oil-on-water dam break (0.8 : 1) the
      returning wave folds the oil into filaments a cell or two wide, and twenty seconds later the box is
      marbled: water-rich below, oil-rich above, blended between, at 0.5 m/s and falling. Particles inside one
      stencil share the grid's velocity, so a mixture finer than the grid feels no buoyancy between its fluids;
      only density differences the grid resolves move. A 0.8 : 1 contrast is also weak: the same dam break with
      mercury under the water (13.6 : 1) is a clean layer over a thin blended band by 15 s, and the 2 : 1
      Rayleigh–Taylor run stirs, then settles light-over-heavy at the top. So the marbling is the weak contrast
      more than the grid; more particles a cell would say how much is the grid. Not a bug in the step, which
      keeps a layered lake still and overturns heavy over light (`TwoFluidTest`).

- [ ] **Surface tension holds a drop together for seconds, not minutes.** `Tension` (the capillary stress of a
      blurred colour, as fluxes across faces so the total force is zero) reaches 0.57 of `σ/R` at radius 12 and 0.49
      at 18, and scales with `σ` and with `1/R` (`TensionTest`). But in the demo's blob (`σ` = 8000) the rim sheds
      a few particles within seconds and the drop begins to drift at ten, and at `σ` = 40000 or more it sprays at
      once and dissolves. The likely cause is that pressure and tension reach the rim by different routes: pressure
      through the particles' own weights, tension through a smooth colour on the nodes, so they cancel only
      approximately and the residual, a fixed fraction of `σ/R`, throws surface particles outward. Node mass in the
      core also creeps up to about twice rest while every `J` stays within 2%, the carried-not-measured `J` above
      showing itself. Two things to try: put the tension in as a pressure on the surface particles, so the same
      impulse carries both, and re-measure `J` from the density now and then. A beading puddle under gravity was
      dropped: at `σ` = 8000 the capillary length is 2.5 nodes, too thin to resolve.

- [ ] **A lake at rest is not at rest, and its node mass creeps.** Started with every `J` at 1, the hot-spot lake
      settles into slow currents (max 0.2 m/s, steady for 30 s) that shear a hot spot into an ellipse: good
      evidence that temperature travels with the fluid, but not still water. And its node mass maximum rises
      from 1.5 to 2.7 of rest over those 30 s while every `J` stays within 5%, with blocky specks along the walls
      where `keepInside` pins particles. Not traced. Starting the lake at its own hydrostatic `J`, and looking at
      whether the pile-up is at the walls, are the first two things to try.
      Update: `J` re-measurement now exists as an option (`Flip.advectRelaxing`, the `relax` parameter), and the
      convection box needs it: without it the fluid lost about a fifth of its volume in 40 s and left the lid,
      and with it the node mass stays at 1.9 of rest instead of climbing to 2.8. It is for one fluid and only where
      the mass is at least 0.8 of rest, and no other scenario uses it yet; the lake at rest would be the test.

- [ ] **Foam has a threshold but no memory and no latent heat, so it is not yet a roaring boil.** The density law
      (`Flip.gridWithBuoyancy`: weight falls by `drop` across `boil` over `width`, and by `superheat` more where a
      node has no nucleation site) makes stones give a fine grain of small pockets and no stones give a few
      coherent ones (`ConvectionTest`; the boiling scenario, with and without stones). But foam is a function of a node's temperature
      at that instant: nothing holds a liquid at the boiling point while it foams, so if the whole bulk climbed past
      the threshold everything would go light at once and buoyancy would have nothing left to drive. The scenarios
      are tuned to keep the core under it (floor 1, lid 0.2, boiling point 0.72). What real boiling does is latent
      heat, which spends the heat on the foam and holds T near the boiling point, and a lag, so foam takes time to
      form and collapse: a per-particle fraction `phi` that follows T with a rate and takes heat from it. The
      fraction of nodes with a stone is the `STONES` knob. The void at the lid, where the cold plume pulls the
      fluid away, is still there at 16 s.

- [ ] **The sliced step and the splat are in the core, and nothing uses them.** The demo's budgeted mode spread a
      keyframe of steps over ticks of a set particle work (`Flip.scatterSliced`, `Flip.advectSliced`,
      `FlipStep.sliced`; `SlicedStepTest` holds the sliced step to the whole one), and drew between keyframes by
      carrying particles along their velocity and splatting them on the host (`ParticleSplat`; measured by
      `InterpolationErrorSweepTest`: 0.17, 0.60 and 2.06 nodes rms at keyframes of 13, 27 and 54 ms, growing with the
      square of the keyframe, and missing collisions rather than acceleration). The world clock replaced it,
      2026-10-09: a slow step now slows the world, and the picture blends two finished steps by the clock's
      prediction, so nothing is guessed. The mode, `SwapEase` and the budget controller's use went with it. What is
      left could still serve the rigid plan's other lever, a step submitted in slices so a GPU shared with drawing
      is never held for long; if nothing takes it up, delete it with its tests.

- [ ] **3D: the step, a lit surface you turn by dragging, a grid size and a level of detail exist; the 2D step's features do not.**
      `Flip3`/`Flip3Step` are the 2D step with a 3×3×3 stencil, a 3×3 `C`, six walls, and a direct atomic scatter (108 adds a
      particle, no sort). `BoxRun` (on the physics lane) runs the 3D dam break in a box of 32 to 96 nodes a side (the Grid knob; it restarts the scenario, and
      the scenario's cells are looked up from the 48-node layout it is written for), as a surface marched from the grid
      (`FluidView3`, `D`; drag to turn, wheel to zoom) or as the flat depth-integrated picture or slice (`V`). The march
      needs `1.1 · 2√3 / (0.6 · 0.5 · node)` steps to cross the box's empty part along its diagonal (`FluidView3.stepsFor`):
      256 is a little short even at 48³, and at 88³ it lost 6% of the water, which a hit threshold that grew with distance
      had been hiding as false hits. Settings, under "3D simulation": the step size (×0.25 to ×2 of what the Courant number
      allows; larger is faster and less stable: it sets how many of the fluid's steps fill a world step), and the particles a
      cell (8, 4, 2, 1). The processing-power setting (the longest a frame spent stepping) went with the move to the world
      clock, which runs steps back to back and slows the world instead.
      `Flip3Test`: a lone particle falls exactly, the scatter conserves mass and momentum, and a dam break in a full-depth
      slab stays in the box, under Ritter's limit (GPU only). `Flip3BenchTest` (`-Dflip.sweep=true`): 32³ with 108k particles
      is 0.23 ms a step and 158% of real time; 48³ with 389k is 0.83 ms and 36%; 64³ with 953k is 1.82 ms and 14%; the scatter is 93% of the step.
      **The level of detail** (`Flip3.lod`) works on groups of eight slots, the particles one cell was seeded with, which
      travel together and sit in octant order. A slot is active while it has mass, and the step skips the others. To thin a
      group, the slot nearest its mean position stops staying, and its mass moves to the stayers in equal shares, 15% of
      what is left each call, with a last full transfer when 0.2% is left; they take its velocity, `C` and `J` as a mass-weighted
      average, so mass, momentum and `Σ m·J` hold on every call (`Flip3LodTest`), and a slot that joins starts at the group's mean with
      the mean velocity there. No search and no distance check: the group is the neighbourhood. It takes about 40 calls (a
      second at 144 Hz) and works while the water moves. 64³, 195k particles, ms a step: 0.78 at 8 a cell, 0.42 at 4, 0.24 at
      2, 0.14 at 1 (about half the ideal, since an inactive slot still gets a thread that exits at once). A dam break at 4, 2
      and 1 a cell against 8: the water's centre within 0.3 node, kinetic energy 1%, 2% and 6% lower, `J` in band; at 1 a
      cell the water is calmer and settles sooner. Positions stay put, so a group's centre of mass moves a little (up to
      0.4 node). The readout's `J` leaves out slots under half a particle's mass, which are carried along as tracers and wander. Still
      to do: an indirect dispatch over the active slots; the camera-distance
      target (`Flip3.lodTarget` is written and tested; the demo drives the same passes by hand); the sort and a scatter that
      uses it; and the features of the 2D step built on it: tension, heat, convection, foam, `J` relaxation, two fluids.

- [ ] **The pump (drain and spout) is 2D and unmarked.** `Pump` is one pass after the advect: a particle inside
      the drain's radius is put at the spout's mouth with velocity `force · direction` (`J` to 1, `C` to 0, mass and
      temperature kept), and those within four radii are pulled toward it. Count and mass never change (`PumpTest`).
      Not done: 3D (`Flip3Step`, and the LOD's inactive slots would need skipping); a mark on the picture where the drain
      and spout are, since the debug view draws only the field; momentum is not conserved across the pair, by design. The demo's "Drain and spout"
      scenario has fixed positions (`Scenario.DRAIN_X` and the rest) and live force and angle knobs. Not yet seen
      running in the window, only tested headless.

- [ ] **Sort particles by their stencil, not their cell.** `Flip` scatters over a 3×3 quadratic stencil
      keyed by `⌊x − ½⌋`, but the sort orders by the cell `⌊x⌋`. Half of a sorted cell's particles have one
      key and half the next, interleaved, so the segmented scatter's runs are about half as long as they could
      be. Offset the sort's key, in `Scatter.sortCount`, by half a cell. Then measure the scatter as it now is: 27 amounts a lane (nine
      nodes, three fields), five shuffle rounds each, against the benchmark's twelve.

- [ ] **MLS-MPM: what the dam break has not tested.** Taller columns, more particles per cell, a second
      body of water, and a scenario run for long enough to see whether `J` drifts. `J` is carried, not
      re-measured, so any error in `tr C` accumulates. `mpm88` does the same thing and it holds there, but that
      has not been checked here beyond 3 s. If it drifts, reset `J` from the node density every so often, or
      move to a per-particle deformation gradient.

- [ ] **The scatter: a segmented subgroup sum, or a gather.** `ScatterTest.gpuScatterCost`, 2²⁰
      particles, workgroup 256, subgroup 32, RTX 5070 Ti, ms per scatter, typical of three runs after a
      half-second warm-up (the 1 ppc row varies ±20%, the rest a few percent):

      | ppc | direct | pre-reduced | gather | segmented | plain stores | direct, random |
      | --- | --- | --- | --- | --- | --- | --- |
      | 1 | 0.07 | 0.05 | 0.04 | 0.065 | 0.06 | 0.36 |
      | 4 | 0.095 | 0.08 | 0.04 | 0.057 | 0.03 | 0.36 |
      | 16 | 0.26 | 0.23 | 0.11 | 0.058 | 0.03 | 0.36 |
      | 64 | 0.62 | 0.51 | 0.27 | 0.058 | 0.03 | 0.37 |

      All but the last column in cell order. The direct scatter is contention-bound: it grows with
      particles per cell while plain stores to the same addresses do not. The workgroup pre-reduction
      (`Scatter.preReduced`) takes only 10–20% off, because each particle still takes an atomic, on a
      shared slot. The gather (`Scatter.gather`, one invocation per node, no atomics) is fastest at 1–4 ppc
      and bit-for-bit repeatable, but needs sorted particles and its cell starts, and slows as ppc rises
      because fewer node invocations each loop over more particles. The segmented sum (`Scatter.segmented`)
      is flat from 4 to 64 ppc — a run of one cell is summed across the subgroup's lanes and takes one
      atomic per node — at 1.7× the direct scatter's speed at 4 ppc and 10× at 64. It needs no sort and no
      starts, only rough cell order, and is right in any order: it tells runs apart by where they start, not
      by key, so a cell split across one subgroup is not counted twice. From random order it is the direct
      scatter's cost, nothing lost. Close to the dispatch floor (0.021 ms, upstream) at every density; the
      rest is the twelve-value scan. *An earlier table was twice as slow at 1 and 4 ppc: idle clocks.*

- [ ] **The fixed-point scatter works; nothing uses it yet, and i32 is coarse.** `FixedScatter`, direct and
      segmented, is the vexelray-lean-proofs `Scatter/` scheme: every schedule, order and backend gives the host's grid
      to the bit, mass and momentum are conserved exactly, a massless node holds no momentum, and it needs no
      optional capability (`FixedScatterTest`). `FixedScatterTest.gpuFixedScatterCost`, 2²⁰ particles, RTX,
      ms, typical of two runs, each density at the finest scale `forRange` fits:

      | ppc | bits (m, v) | f32 direct | fixed direct | f32 segmented | fixed segmented |
      | --- | --- | --- | --- | --- | --- |
      | 1 | 12, 12 | 0.07 | 0.07 | 0.07 | 0.07 |
      | 4 | 11, 11 | 0.10 | 0.10 | 0.058 | 0.058–0.09 |
      | 16 | 10, 10 | 0.26 | 0.26 | 0.058 | 0.058–0.09 |
      | 64 | 9, 9 | 0.77–0.88 | **0.033** | 0.058 | 0.07–0.09 |

      So the bits cost nothing. From random order all four are 0.35–0.45. At 64 ppc the direct integer scatter
      beats every f32 schedule, correctly (checked at that density). Likely cause: the hardware or driver
      combines one subgroup's integer adds to the same address, which a subgroup in cell order all is, and
      does not do this for float. Not confirmed. The fixed segmented column wavers between two levels.

      Open: (1) **Precision.** At these densities i32 leaves 9–12 bits each for mass and velocity, a quantum
      of 2⁻⁹ to 2⁻¹², against f32's 2⁻²⁴ relative. Two ways past it: i64 atomics (optional,
      `shaderInt64Atomics`; supirvast does not lower them yet), or each field as a high and a low i32
      register. The split is not free: each register wraps on its own, so a low total that overflows loses its
      carries into the high one, which `Accumulate.lean` does not cover. Keep the low parts narrow enough that
      every node's low total fits, e.g. 16 bits with `2·K·2^16 < 2^32`. Then `read_exact_of_bound` holds for
      each register separately, and read-back folds the carries in: `Σhi·2^16 + Σlo`. The headroom costs
      bits. (2) **The offset is quantised to 2⁻¹⁰ of a cell** (`FixedScatter.OFFSET_BITS`). Float weights
      floored differently on the device: its compiler reordered `(ax·ay)·M` into `ax·(ay·M)`. Integer weights
      leave nothing to reorder, but a finer offset needs wider registers. (3) **Use it in the particle step**
      once MLS-MPM settles. The 3×3 scheme is proved (vexelray-lean-proofs `Scatter/Stencil.lean`), against
      `Flip.Stencil`'s weights, numbering and closed clamp. Mass: floor every node's share but the centre's (`k = 4`), and give
      the centre the rest. It is exact and never negative (`sum_quadraticShares`, `quadraticShares_nonneg`). The
      centre weighs at least ¼ wherever the particle is, so it takes the remainder's error of under 8 quanta
      on a large share (`quadraticShares_center`). A corner could weigh nothing. Momentum is not mass share ×
      velocity here: each node gets `(w·m)·(v + C·d) + w·s·d`. The `C·d` and impulse terms cancel over the
      stencil because the weights' first moment is zero, so the exact total is `M·V` (`sum_affine_amount`),
      but floored node by node they do not cancel. So compute each node's exact amount, floor it for the eight
      other nodes, zero it where the mass share is zero, and give the centre `M·V` minus their sum. That target
      is an integer only if `V` is, so quantise the particle's velocity first and use that. Momentum is
      then conserved exactly (`sum_quadraticMomentum`). The centre always has mass, so no node holds momentum
      without mass (`quadraticMomentum_eq_zero`). *To size:* with the offset at `F/2^b` the quadratic weights
      are exact integers only over `2^(2b+1)` per axis, because of the halves, so `2^(4b+2)` in 2D. At
      `b = 10` that is `2^42`, so the share products need 64-bit intermediates (non-atomic `shaderInt64`,
      optional but common) or far fewer offset bits.

- [ ] **Sorting to gather does not pay for itself every step.** The sort by cell is a five-pass counting
      sort (count and rank by integer atomic, a three-pass workgroup-memory scan, permute): SupirVast's
      `CountingSort`, keyed by cell in `Scatter.sortCount`, where the fluid's own `particle.Sort` was. It is
      exact against the host's sort on both backends and needs no optional capability.
      `SortTest.gpuSortCost`, 2²⁰ particles, RTX, ms per step, typical of three runs — dispatched one by one, and recorded once as a
      `DispatchSequence` run as one submission:

      | ppc | input | sort | sort + gather | sort, seq | sort + gather, seq | direct | segmented |
      | --- | --- | --- | --- | --- | --- | --- | --- |
      | 4 | nearly sorted | 0.17 | 0.21 | 0.12 | 0.14 | 0.095 | 0.057 |
      | 4 | random | 0.33 | 0.37 | 0.29 | 0.35 | 0.36 | 0.36 |
      | 16 | nearly sorted | 0.20 | 0.31 | 0.16 | 0.25 | 0.26 | 0.058 |
      | 64 | nearly sorted | 0.15 | 0.41 | 0.11 | 0.36 | 0.62 | 0.058 |

      Per step on the input a solver actually has — nearly sorted, since advection moves a particle a
      fraction of a cell — the segmented scatter wins everywhere, even against the sequenced sort + gather.
      The sequence saves ~0.045 ms of the sort, not the ~0.1 an earlier estimate here claimed: that one
      timed each pass alone, which is host-bound, whereas the five passes of a real sort already overlapped
      their host cost with the device's work. What is left is device time — the permute (0.07 ms nearly
      sorted, 0.16–0.2 random) and the idle between passes that depend on each other. So: scatter segmented
      every step, and sort only every few steps, to keep the order that makes its runs long. The sort is not
      stable, so the gather's bit-for-bit repeatability does not survive it.

## Upstream

Limits of the stack that `-core`'s IR runs on, found while setting this project up. Whether each one
matters depends on the approach.

- [ ] **Every separate dispatch costs ~0.021 ms; a `DispatchSequence` pays it once.** Measured by
      `SortTest.gpuSortCost` with an empty kernel on the RTX: 0.022 ms one at a time, 0.003 ms each in a
      sequence of five. The sort uses one (entry above) and gains ~0.045 ms, and `ParticleSimulation` records
      the particle step and the sort as one sequence each. Not yet used by the shallow-water step, which
      dispatches one pass per step, so its gain is in recording several steps per submission — the rotation
      of two states, three speed buffers and two budgets repeats every six steps, so a sequence of six steps
      is a fixed set of buffers.

- [ ] **The engine cannot dispatch compute inside a frame** (fix belongs in `vexelray`).
      `TechniqueContext` names pure compute only as a future technique kind. The 3D simulation goes round it: it runs
      on the window's own device, on the compute queue the application lends the physics lane, and the surface reads
      a copy kept on that device with no readback. The 2D one runs there too, but `DebugView` colours from host
      arrays, so every picture is read back to the host and written into the window's storage buffer: cheap at 128²,
      and the readback is needed for the diagnostics anyway, but it is a copy that one device would not make.
