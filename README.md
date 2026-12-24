# Unified Solver

A GPU-based unified particle solver for Unity in the spirit of NVIDIA Flex
(Macklin et al. 2014, *Unified Particle Physics for Real-Time Applications*).

Granular materials, rigid and soft bodies, cloth, ropes, fluids and gases are all built from particles and
constraints and run in a single compute-shader solver, so they interact with each other two-way. The solver uses
XPBD with the Small Steps approach (n substeps, one iteration each).

> **Status:** rewrite in progress. The previous implementation lives on the `main` branch.
> See [ROADMAP.md](ROADMAP.md) for the phases, their order and the acceptance criteria.

## Requirements

- Unity 6000.3 with the Universal Render Pipeline
- A graphics API with compute shaders: Metal, DirectX 11/12 or Vulkan

## Getting started

1. Clone the repository and open it as a Unity project.
2. Open a sample scene in `Assets/unified-solver/Samples/Scenes/` and press Play:
   - `01_Chains`: chains with different compliance, a driven anchor and a loose rope. R rebuilds.
   - `02_SandCastle`: a castle of self-colliding particles that keeps its shape through friction (Flex Fig. 11).
     F toggles friction, R rebuilds.
   - `03_Colliders`: sand in a rotating drum of box colliders, and sand poured onto a mesh collider (the bunny as a
     signed distance field). F toggles friction, Space starts and stops the drum, R rebuilds.
   - `04_ClothAndRopes`: a flag in the wind, a sheet draped over the bunny, a balloon, a rope pendulum that snaps
     at 45 N and an unbreakable rope. W toggles the wind, R rebuilds.
   - `05_RigidAndSoftBodies`: a tower of boxes, rings dropped into a bin, and a rigid, a soft and a plastic bunny.
     R rebuilds.
   - `06_Fluids`: a tank of water with a ball of water dropped into it and boxes that float or sink by their
     density, a stream poured into a drain, and a water balloon that is pulled open after 4 s. T tears the balloon
     early, P switches between the fluid surface and the particles, R rebuilds.
   - `07_FluidRendering`: a bunny taking a bath (PBF Fig. 1), with clear water and dyed water released from both
     ends of the tub, drawn as a fluid surface. P switches to the particles, R lets the water go again.
   - `08_SmokeRoom`: a room filled with air and a hot plate on its floor. The smoke rises in a column and spreads
     under the ceiling (Flex Fig. 14/15). P shows the gas particles, R starts again.
   - `09_SmokeAndCloth`: a jet of hot gas from a pipe and a cloth that swings down through it and knocks over a
     tower of cubes (Flex Fig. 16). P shows the gas particles, R starts again.
   - `10_Playground`: everything in one solver, to be dragged about with the mouse: rigid, soft and plastic bodies,
     cloth, a ball, ropes, sand, water with a tap and an overflow, and smoke. Drag with the left button, scroll to
     push away or pull closer. W toggles the wind, P the particles, R rebuilds.
   - `11_LargeWater`: 65 000 water particles in a basin with piers, floating boxes and a paddle that makes waves,
     with spray, foam and bubbles.
     P switches to the particles, R lets the water go again.
   - `12_LargeSmoke`: 41 000 gas and 131 072 smoke particles in a hall with two fires and a shelf. P shows the gas
     particles, R starts again.
   All samples run at a time step of 0.02 s, see [Time step](#time-step).
3. To add a solver to your own scene: **GameObject → Unified Solver → Solver**. This creates a `Solver` and a
   `ParticleRenderer`. Add **Unified Solver → Solver Debug HUD** for statistics and live parameters (toggle with F1).

Particles live in the space of the solver's transform. Cloth, ropes and bodies have components (below); anything
else is built from particles and constraints through `Solver.Core`:

```csharp
SolverCore core = solver.Core;
var slots = new int[2];
core.TryAllocateParticles(slots);
core.WriteParticles(slots, new[]
{
    new ParticleState(new Vector3(0f, 2f, 0f), inverseMass: 0f), // kinematic anchor
    new ParticleState(new Vector3(1f, 2f, 0f), inverseMass: 1f),
});
core.AddDistanceConstraint(new DistanceConstraint(slots[0], slots[1], restLength: 1f, compliance: 1e-4f));
```

A new core starts empty, so re-create particles in `Solver.CoreCreated` (see `ChainsSample`).

Particles collide when their groups differ, or when both have the self-collide flag
(`ParticlePhase.Make(group, ParticlePhase.SelfCollide)`). Contacts use one particle radius per solver
(`SolverSettings.particleRadius`) and the friction coefficients in `SolverSettings`.

## Time step

A solver advances in fixed steps of `SolverSettings.timeStep`, 0.02 s by default and in all samples. Collision
detection runs once per step, and each step is split into substeps with one or more iterations. How many a scene needs
depends on what is in it. These settings are stable at 0.02 s:

| Content | Substeps × iterations | Sample |
|---|---|---|
| Chains, light ropes | 10 × 1 | 01 |
| Granular materials | 20 × 1 | 02, 03 |
| Cloth | 30 × 2 | 04 |
| Ropes with heavy ends | 60 × 1 | 04 |
| Rigid bodies | 10 × 4 | 05 |
| Soft and plastic bodies | 20 × 1 | 05 |
| Water with bodies or balloons | 4 × 10 | 06 |
| Water | 3 × 4 | 07 |
| Gas and smoke | 3 × 4 | 08 |
| Gas with cloth and bodies | 3 × 6 | 09 |
| Everything together | 6 × 4 | 10 |

The default of 10 × 1 suits chains and also holds water up to about 20 particle layers deep. Rendering shows the last step
without interpolating between steps, so on a 60 Hz display about every sixth frame repeats the previous one.

## Cloth and ropes

Add **Unified Solver → Cloth** to a child of a solver. It turns a mesh into cloth: every distinct vertex
position becomes a particle (seams are welded), every edge a stretch constraint and every pair of triangles a
bending constraint. Without a mesh it uses a 1 × 1 m grid; `ClothMeshes.Grid` and `ClothMeshes.Icosphere` create
suitable meshes in code. Pin regions (boxes in mesh space) hold vertices in place and follow the transform. The
settings cover areal density, stretch and bending compliance (0 = inextensible), tethers to the pins, self-collision,
air drag and lift (with `SolverSettings.wind`) and, for closed meshes, a pressure: the enclosed volume is held at
pressure × rest volume, so 1 keeps the volume and larger values inflate the skin. A tear force above 0 lets
overloaded edges tear, one per step; a torn closed cloth stops holding its volume (`ClothInstance.Torn` reports the
removed triangles).

Add **Unified Solver → Rope** for a rope between two points: a chain of particles with stretch links and
bending struts, optionally pinned at either end and with a weight at the end. A break force above 0 lets links snap
when they are overloaded for about a time step (`LinksBroken` reports them); a rope's links break one per step.

Both draw themselves with the lit URP shader `SolverMesh` (colour, texture, specular, shadows) straight from the
solver's buffers. Under the hood they use `ClothInstance` and `RopeInstance`, which also work on a bare `SolverCore`.

Tips:
- **Substeps.** Constraints are solved with Gauss-Seidel over graph colours, so stiff cloth works at moderate substep
  counts, but a stiff edge under a force F still stretches by about F h² / m per substep. Light cloth under large
  loads needs more substeps (the sample's cloth uses 30 substeps with 2 iterations, its ropes 60 with 1).
- **Two iterations calm folds.** With 1 iteration a fold of a resting sheet can keep fluttering by about 0.5 mm.
  Half the substeps with 2 iterations cost the same number of constraint sweeps and come to rest more reliably.
- **Damping.** `SolverSettings.damping` damps all velocities (1/s) and stands in for the internal friction of fabric;
  it does not change resting shapes, unlike the damping in the cloth and rope settings.
- **Resolution.** Particles cover the surface only if mesh edges are at most 2 × the particle radius.
- **Keep scenes near the solver's origin**: float precision limits how still a resting cloth can be far away.

## Rigid, soft and plastic bodies

Add **Unified Solver → Body** to a child of a solver. The shape is a box, a ring (torus) or a mesh. A mesh is
filled with particles from its signed distance field: bake it with **Assets → Unified Solver → Bake SDF**, or leave
the field empty and the body bakes it when it is created (the mesh must be readable). Each particle keeps the
distance and direction to the surface, so bodies that interpenetrate are pushed apart along the right normals
(Flex §5.1). One component can create a grid of copies, optionally with random orientations. The bodies are
drawn with one instanced call per component, straight from the solver's buffers.

The material sets the density and the shape matching:
- **Compliance 0** is rigid. Above 0 the body is soft: every particle is held to its place in the best-fitting
  pose like a mass on a spring, and 1/√compliance is the angular frequency of that swing (1e-3 s² ≈ 5 Hz).
- **Plasticity:** deformation beyond the yield becomes permanent at the creep rate (1/s), up to a maximum. It needs
  a compliance above 0.

Under the hood the component uses `BodyShape` and `BodyInstance`, which also work on a bare `SolverCore`.
`SolverCore.ReadBodyStates` returns centre of mass, rotation and the rest-to-solver transform.

Tips:
- **Iterations.** Rigid bodies resting on each other need a few iterations per substep: a pile of rings in the
  sample uses 10 substeps × 4 iterations. With 1 iteration, piles slowly sink into each other.
- **Soft bodies want 1 iteration.** More iterations make them stiffer than their compliance.
- **Soft bodies sag** by about (particles / particles touching the ground) × g × compliance. Use small compliances
  (the sample's soft bunny uses 5e-5) and some `SolverSettings.damping` so they settle.
- **Stacks:** `SolverSettings.stackMassScale` (Flex Eq. 21) makes stacks settle faster and compress less.
- **Size:** the particle diameter 2r is the lattice spacing, so features thinner than 2r disappear. Shape matching
  converges more slowly with more particles per body, so small to medium bodies work best (Flex §11).

## Fluids

Add **Unified Solver → Fluid** to a child of a solver to fill a box, a ball or the inside of a baked distance field
with fluid, **Unified Solver → Fluid Emitter** for a stream from a disc along the transform's forward (blue) axis,
and **Unified Solver → Fluid Drain** for a box that takes the fluid entering it out of every solver. The fluid is
Position Based Fluids (Macklin & Müller 2013) inside the unified solver (Flex §7): every fluid particle carries a
density constraint, and solid particles, colliders and the ground count in the density. Bodies therefore float or
sink by their density, fluids of different densities layer, and each particle group is a fluid of its own that
does not mix with the others. Under the hood the components use `FluidInstance`, `FluidShapes` and `FluidEmitter`,
which also work on a bare `SolverCore`.

`SolverSettings` holds the fluid parameters: XSPH viscosity and vorticity confinement (PBF), surface tension and
adhesion to solid particles (Akinci et al. 2013), artificial pressure, the weight of solids in the density, and the
relaxation of the density constraint. A `ParticleRenderer` draws fluid in its own colour; set its filter to
fluid only when bodies and cloth draw themselves. For a liquid surface, see [Fluid rendering](#fluid-rendering).

Tips:
- **Substeps and iterations.** What counts is their product and the depth of the fluid in particle layers. At a time step
  of 0.02 s:
  - 3 substeps with 4 iterations, as in scene 07, and the default of 10 with 1 hold a dam break of 23 layers;
  - 4 substeps with 10 iterations, as in scene 06, keep a ball of water dropped into a pool within 1 % of the
    rest density;
  - 46 layers need about 20 substeps with 2 iterations;
  - 1 substep, or 3 with 1 iteration, is too coarse.
- **Fluid Expansion Time** is how long strongly compressed fluid takes to expand. At 0 it expands at once, which throws
  particles away, the harder the shorter the substeps.
- **Surface tension** of Akinci's γ = 1 is meant for millimetre particles. Its accelerations do not shrink with the
  particle size, so centimetre particles want γ ≤ 0.1 (the sample uses 0.05). Stronger tension pulls thin streams
  apart and back into the emitter.
- **Fluid contacts are frictionless**, against colliders and the ground too, so droplets that leave a container
  slide away. Keep fluid in containers, or let drains catch it.
- **Water balloons** need a cloth particle at least half as heavy as a fluid particle and mesh edges of about 2r,
  or the fluid squeezes through the cloth (the sample: 30 kg/m² at r = 2.5 cm).
- **Pinning and moving particles is infinitely strong.** When pulling cloth open that way, stop before letting go,
  or overstretched edges snap back (see `FluidsSample`).

## Fluid rendering

Add **Unified Solver → Fluid Surface Renderer** to a solver to draw its fluid as a smooth liquid surface instead of
particles, as PBF §7 does:
1. Every fluid particle becomes an ellipsoid stretched along the fluid's surface (Yu & Turk 2010).
2. The ellipsoids are splatted into a depth buffer.
3. The depth is smoothed by screen-space curvature flow.
4. The result is shaded with Fresnel reflection, refraction and absorption by the fluid's thickness
   (van der Laan et al. 2009).

It works with the Universal Render Pipeline through the render graph. Every game and scene view camera draws it
with no renderer feature to add, and a camera draws the renderers on the layers in its culling mask. Set the
solver's `ParticleRenderer` to draw all particles but fluid, or disable it, so the fluid is not drawn twice.

The settings group as follows:
- **Particles:** how anisotropic the ellipsoids may get, and when a particle counts as isolated and becomes a small
  sphere.
- **Screen space:** the resolution of the fluid buffers, and the number and reach of the smoothing iterations.
- **Shading:**
  - the colour and absorption per metre of the fluid
  - Fresnel reflectance and refraction strength
  - the highlight
- **Debug:** a debug view of the normals, the thickness or the bare shape.

Fluids of other particle groups get their own appearance in the renderer's group list, such as dyed water next to
clear water.

Tips:
- **Clear water absorbs red most.** The default appearance absorbs 2.4, 0.65 and 0.35 per metre in red, green and
  blue. Raise all three for murky liquids. Give the colour a bright value for milky or opaque ones.
- **Smoothing** (λ of Yu & Turk) is off by default. The curvature flow smooths the surface instead, and above
  about 0.25 particles below the surface start to show through.
- **Half resolution** (the default) is about four times cheaper and smooths further for the same number of
  iterations.
- **Performance:** the fluid pass is cheaper than the solver. The solver's cost grows with substeps × iterations per
  second, plus one neighbour search per step. The solver drops steps it has no time for, and the water then runs in
  slow motion. For scale: on a MacBook with an M4, a step of 3 × 4 takes about 3 ms for 16 000 water particles and
  12 ms for 65 000, and at 0.02 s there are 20 ms for it and the rendering.

## Spray, foam and bubbles

Liquid can throw spray and make foam where it breaks and traps air (Ihmsen et al. 2012). To switch it on:
1. Set **Foam → Max Particles** in the solver settings, for example to 65536. It is read when the solver is created.
2. Add **Unified Solver → Foam Renderer** to the solver.

The particles appear by themselves and have no effect on anything. With little liquid around it a particle is spray and
flies on its own. Inside the liquid it is a bubble that is carried along and rises, and at the surface it floats as foam.

The solver settings say how much there is and where:
- **Trapped Air** and **Wave Crests:** how many particles appear where water crashes into water, and on breaking waves.
- **Closing Speed, Crest Curvature and Speed** are ranges: below the first value there is no foam, from the second on
  there is most. For more foam in calm water, lower **Speed** first.
- **Lifetime, Rise Speed and Drag** set how long the particles last and how they move in the liquid.

The renderer's settings are colour, opacity, size and how long the streaks of fast drops are.

Tips:
- **Pool size:** when the pool is full, new particles replace the oldest, so foam that vanishes too early needs a
  larger pool.
- **Small scenes are slow scenes.** The default ranges suit water that moves at 1–2 m/s. A glass of water needs lower
  ones.
- **Cost:** in scene 11, a pool of 65 536 adds about 1 ms to a step of 16 ms. Drawing the foam of the calmed scene, about
  9000 particles, does not show in the frame time.

## Gases and smoke

A gas is a fluid with **Gas** on in its fluid settings (Flex §7.2). It fills space without a liquid surface, and it
is drawn by the smoke it carries: diffuse particles that move with the gas's velocity and have no mass.

- **Closed rooms:** fill the room with **Unified Solver → Fluid** (Gas on, temperature 0), and add **Unified Solver
  → Gas Heater**. The heater is a box that heats the gas inside it and releases smoke into it.
- **Open plumes:** **Unified Solver → Gas Emitter** emits hot gas with smoke from a disc along its forward axis.
  The interior of the disc leaves faster than the gas around it. The gas is removed after its lifetime, and with
  **Remove Without Smoke** (on by default) also wherever no smoke reached it during a frame (Flex §7.2.2).
- **Drawing:** add **Unified Solver → Smoke Renderer** to the solver. It sorts the smoke back to front and draws it
  as soft sprites that grow and fade over their lifetime, lit by the main light through a shadow map of the smoke
  itself (Flex §7.2.4). Like the fluid surface, it needs no renderer feature. Set the solver's `ParticleRenderer`
  to draw all particles but fluid, or disable it.

The solver settings hold the gas parameters:
- **Gas Buoyancy** b: gas at temperature T feels −b·T times gravity, so cold gas floats and hot gas rises. A negative
  value makes a heavy gas that sinks.
- **Gas Cooling:** the rate at which the temperature falls.
- **Gas Drag** (Flex Eq. 29): gas at a free surface relaxes towards the wind at this rate.
- **Gas Turbulence** (Flex Eq. 30–32): where hot gas borders cold gas or free air, gravity winds up vortices that
  roll up the edges of a plume.
- **Gas Cohesion:** weak cohesion that keeps an open plume dense enough to carry its smoke.
- **Max Diffuse Particles:** the size of the smoke pool. When it is full, new smoke replaces the oldest.

The smoke renderer's settings are colour, opacity at birth, size and growth over the lifetime, the extinction of the
light in the smoke, the softness where smoke meets the scene, and the resolutions of the shadow map and of the smoke
buffer. Under the hood the components use `GasEmitter` and `SmokeSource`. `SolverCore.EmitDiffuseParticles` and
`ReadDiffuseParticles` work on the smoke directly.

Tips:
- **Steps:** at a time step of 0.02 s, scene 08 uses 3 substeps with 4 iterations and scene 09, where gas and cloth
  meet, 3 substeps with 6. Flex's 2 steps of 1/120 s per frame with 6 iterations work too. With 1 substep at 0.02 s
  the cloth swings as if through honey and gets tangled.
- **Smoke is cheap to simulate:** 65 536 smoke particles take a tenth of a step with 16 384 gas particles. Drawing
  them costs more, and grows with the screen area they cover. **Max Lines** and **Resolution Scale** of the smoke
  renderer limit it.
- **Removal without smoke needs enough smoke.** A low smoke rate thins out the plume. Leave it off for gas that fills
  a closed room.
- **Drag stops jets.** Flex's drag of 50/s stops a jet of 1.5 m/s within about 0.3 m. Lower it for jets that should
  travel further.

## Dragging with the mouse

`SolverCore.Grab` holds something and drags it to `GrabTarget` until `ReleaseGrab`; `TryPickParticle` finds what a ray
hits. For mouse control, add the sample's `MouseGrabber` component to a scene and assign the solver:

```csharp
if (core.TryPickParticle(ray, out int slot, out _))
{
    Vector3 heldPoint = core.Grab(slot, GrabSettings.Default);
    core.GrabTarget = heldPoint + Vector3.up;   // set it again whenever the target moves
}
```

- **What is held:** a rigid body as a whole at the picked point, so it swings from the hand; cloth and ropes at a patch
  around it; a third of a soft body; of sand or water a handful. Smoke and pinned particles cannot be held.
- **The force is bounded** by the mass of the held object (`GrabSettings.maxAcceleration`), so pinned or trapped things
  give way instead of being torn through the obstacle. The speed is bounded too.
- **Very soft bodies snap:** dragged past an obstacle, a bunny with a compliance of 1e-3 s² got caught, and single
  particles sprang back at up to 50 m/s. At 1e-4 and below it stayed around 10 m/s.
- `TryPickParticle` and `Grab` read the particles back from the GPU: call them on a click, not every frame.

## Colliders

Add **Unified Solver → Solver Collider** to a GameObject with a Sphere, Box or Capsule collider, or set its source
to an infinite plane (normal = transform up) or to a signed distance field. Bake the field from a mesh with
**Assets → Unified Solver → Bake SDF** (select a mesh or model; the mesh must be readable). Colliders are kinematic:
move their transforms freely, and the motion carries particles along through friction. They push particles but get
no force back. Without components, pass `SolverColliderShape` values to `SolverCore.SetColliders` every frame.

## Project layout

```
Assets/unified-solver/
  Papers/    reference papers
  Runtime/   solver library (assembly UnifiedSolver.Runtime)
  Editor/    editor tooling
  Samples/   sample scenes and assets
  Tests/     EditMode tests
```

## References

- Müller, M. et al. (2007). *Position Based Dynamics*.
- Macklin, M. & Müller, M. (2013). *Position Based Fluids*.
- Macklin, M. et al. (2014). *Unified Particle Physics for Real-Time Applications*.
- Macklin, M., Müller, M. & Chentanez, N. (2016). *XPBD: Position-Based Simulation of Compliant Constrained Dynamics*.
- Bender, J., Müller, M. & Macklin, M. (2017). *A Survey on Position Based Dynamics*.
- Macklin, M. et al. (2019). *Small Steps in Physics Simulation*.
- Müller, M. et al. (2016). *A Robust Method to Extract the Rotational Part of Deformations*.
- Akinci, N., Akinci, G. & Teschner, M. (2013). *Versatile Surface Tension and Adhesion for SPH Fluids*.
- Yu, J. & Turk, G. (2010). *Reconstructing Surfaces of Particle-Based Fluids Using Anisotropic Kernels*.
- Ihmsen, M., Akinci, N., Akinci, G. & Teschner, M. (2012). *Unified Spray, Foam and Bubbles for Particle-Based
  Fluids*.
- van der Laan, W. J., Green, S. & Sainz, M. (2009). *Screen Space Fluid Rendering with Curvature Flow*.
