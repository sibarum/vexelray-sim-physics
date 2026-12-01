# Architecture

## Where this sits

| Folder | What it is |
| --- | --- |
| `vexelray-sim-core` | What every simulation shares: the kernel body, a step as passes over named buffers, the clock, the work budget, the camera, the panel's rows. Infrastructure, never technique. |
| `vexelray-sim-fluid` | The fluid solver and its experiments. |
| `vexelray-sim-rigid` | The rigid-body solver and its experiments. |
| `vexelray-sim-physics-core`, `-gui` | This: the two coupled, and the front door. |

All four are in this repository, each in its folder. Dependencies point downward only. The fluid and the rigid bodies do not know about each other, so the coupling has
nowhere to live but here.

## The front door

An application asks for physics by depending on this, and gets the fluid, the bodies and the coupling as one thing.
What is behind the door can change, whether a solver is replaced or a third simulation joins, without the
application changing. The fluid and rigid repos stay what they are, benches for their own experiments, each with
its own demo of readings. The demo people actually open is this one.

## One step

A step in every simulation is data: passes over named buffers (SupirVast's `dev.supirvast.vastir.pass`), run by
SupirVast's `PassRunner`. So the coupled step is the fluid's passes and the rigid step's, with the coupling's passes
between them. The whole thing is recorded as one dispatch sequence, and the buffers they share are bound by name.

Two things follow:

- **Buffer names need a namespace per simulation.** Both will have a `params`. Prefixing them, or binding them by
  owner and name, is the first thing a coupled step needs. Nothing about it is a simulation's, so the fix belongs
  in SupirVast's pass types.
- **The contract between the two belongs in `vexelray-sim-core`**: what a solid is to the fluid (where its surface
  is, and how fast it moves), and what the fluid gives back (the force and torque on it). Neither side should have
  to import the other to meet it.

## The boundary contract, as built

Built 2026-11-18, with the floating box as its first test. It is two records in `vexelray-sim-core`
(`dev.vexelray.sim.core.coupling`), in metres, seconds and radians, in the world's frame, `y` up:

- **`Solid`**: a solid as the fluid sees it, at one instant. An oriented box: its centre, a unit quaternion taking
  its own frame to the world's, its half extents, its centre's velocity and its angular velocity. It says what is
  inside it and how fast its material moves at a point.
- **`Load`**: what the fluid did to it over an interval. The force, and the torque about its centre, each the
  impulse the fluid gave over the interval's length. Gravity on the body is the body's, and is not in it.

A coupled interval runs one way round. The body says where it is (`BoxSimulation.solid`). The fluid runs the interval
with the solid held there, moving at that velocity (`ParticleSimulation3.solid`), and says what it did
(`ParticleSimulation3.load`). Then the body runs the interval with that load on it (`BoxSimulation.load`). Neither
simulation imports the other; each meets the contract, and `Coupling` (vexelray-sim-physics-core) passes one to the
other over two interfaces, `CoupledFluid` and `CoupledBodies`, which -gui's `CoupledWater` and `CoupledBoxes` meet
with the two runners. An interval is a whole number of the fluid's steps, as near as that comes to the exchange asked
for.

- **The fluid's side** is a grid pass (`Flip3.gridWithSolid`): a node the box covers takes the velocity of the
  solid's material there, but keeps whatever it had moving out through the nearest face, and a wet node within half a
  node outside loses what it had moving in along the surface's normal (2026-11-29). So the fluid cannot enter the box,
  slides along it and leaves it freely, and water the box overtook leaves it again under its own pressure. (Every
  covered node once took the material's velocity outright: water the box's face overtook rode inside it, its `J`
  frozen, which lost water at every plunge.) A wet node adds the momentum it gives up to `gix, giy, giz`. Their sum over the interval, over its length, is the force; the sum of each node's
  offset crossed with its impulse, the torque (`Flip3.solidLoad`). Pressure reaches the solid through the momentum
  the scatter put on those nodes, so buoyancy needs nothing of its own.
- **The bodies' side** is a force and torque from outside on each box (`Boxes.EXTERNAL`), applied as each substep
  begins, beside gravity: `v += h F / m`, `L += h τ`.

`FloatingBoxTest` (vexelray-sim-physics-gui, `-Pphysics`) couples a 40³ fluid and one box every two milliseconds (every one at first; the two settle the same): a box at
half the water's density, let go on the surface, settles 0.09 of a cell higher than Archimedes says, with the water's
lift equal to its weight, 70.6 N. (It was a quarter of a cell deep while the solid was only the nodes inside it.) The root `docs/TODO.md` has what
is left.

## The coupled demo

`vexelray-sim-physics-demo` (2026-11-18) is the first application of the two together: a box let go above still
water. It has the same shape as each simulation's own demo. `Physics` is a component on a lane of its own, lent the
compute queue and `Feeds`; it makes the water and the box on that queue, couples them every two milliseconds with a
`ChainedCoupling` (`Coupling`'s exchange kept on the device, one submission an exchange, the host waiting once a world
step), and keeps the water's grid and the box's step in two device-written feeds once a world step. `Screen` is
a `@View` with the panel and the readings: the box's height against where Archimedes puts it, the water's lift
against its weight, the world's speed.

**One picture of two simulations.** Both feeds are bound in one `TechniqueView` with a depth buffer. The box's
technique draws first (sky, floor, box), the water's march second. Both draw through one lens: the march takes
`RigidTechnique.FOCAL_LENGTH`. Both share one camera: the same `Orbit`, of the same box mapped to a cube two units
across. Both use one depth convention: the box's ray tracer writes the march's `ClipDepth` from its own hit distance
(`RigidTechnique.depth`). So the water hides what is under it and the box shows above it, per pixel, with nothing
composited by hand.

**The water sees the box's picture** (2026-11-19). The water's own shading already mirrored a sky by Fresnel, glinted
in the sun and dimmed what was behind it by Beer–Lambert absorption; what it reflected and showed through was a sky
and a backdrop of its own. In the coupled demo its two rays trace the box's picture instead
(`SurfaceTechnique.Surroundings`): `RigidTechnique.surroundings` makes the box's ray tracer a function another shader
can call, `vec4 trace(vec3 from, vec3 along)`, in the orbit's units, reading the box's feed at a second binding of the
water's technique. The reflected ray shows the box above the water and that picture's sky; the refracted ray shows the
floor and the box under the water, through the water it crosses on the way, which the walk into the water now
measures as far as what the ray meets. The glints come from the box picture's light. Neither simulation's module
takes the other: the fluid declares what it calls and where it reads, the rigid bodies offer the function, and the
demo hands one to the other. `SeenThroughWaterTest` (vexelray-sim-physics-gui) has spirv-val check the two together.

**The water in a pool, lit by its surface** (2026-11-19). The water's refracted ray now ends on a tiled lining at the
grid's box, unless the box's picture meets something nearer, and the floor is lit by vexelray-sim-fluid's `Caustics`:
light traced from the sun through each step's surface, kept with that step's grid (see vexelray-sim-fluid's
architecture). The coupling's part is the shadow: the physics lane hands the box's `Solid` (sim-core's contract) to
`Caustics.run` with the box picture's light, so the photons the box stands in front of never reach the floor. The panel's
"Colours parted" (`Messages.Light`) sets how far red and blue part, from water's own to forty times it.

**A sky to mirror** (2026-11-20). The box picture's sky (`Picture.background`, vexelray-sim-rigid-gui) was a dark grey,
so the water at a grazing angle mirrored almost nothing. It is now the water's own sky in display gamma (pale at the
horizon, blue overhead, a dark ground below the line) with the sun's disc and a warm glow where the picture's light
comes from. The water's far side mirrors it, and the rigid demo has the same sky.

**Shadows both ways** (2026-11-20). The water's shading traces one more ray into the box's picture, from the surface
toward the sun, and where the box is in the way the surface loses its glints and the sun's share of its scattered
light. What the refracted ray brings back of the box under the water is dimmed by the water between that point and the
sun, sampled from the fluid's own mass, since the box's picture lights it as though there were no water.

**Light on the box under the water** (2026-11-20). `Caustics` lands the photons that meet the box under the water on
its faces, and the water's shading relights what it sees of the box there: the share of the box picture's light from
everywhere (`RigidTechnique.ambient`, handed over in `Surroundings`) comes through the water over it, and the sun's
share is what the photons left on that face, waves and all, in place of the cosine the box picture lit it by.
