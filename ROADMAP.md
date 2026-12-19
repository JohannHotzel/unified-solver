# Roadmap

Goal: a unified particle solver for Unity in the spirit of NVIDIA Flex. Granular materials, rigid and soft
bodies, cloth, ropes, fluids and gases all run in a single GPU solver and interact with each other.
The project is a plain Unity project (not a UPM package) that can be cloned and opened directly.

Every phase ends by reproducing a figure from the papers. That figure is the acceptance test for the phase.

## Papers

All papers are in [`Assets/unified-solver/Papers/`](Assets/unified-solver/Papers/). Short names used below:

| Short name | File | Paper |
|---|---|---|
| **PBD** | `1_posBasedDyn.pdf` | Müller et al. 2007, *Position Based Dynamics* |
| **XPBD** | `2_XPBD.pdf` | Macklin et al. 2016, *XPBD: Position-Based Simulation of Compliant Constrained Dynamics* |
| **SmallSteps** | `3_smallsteps.pdf` | Macklin et al. 2019, *Small Steps in Physics Simulation* |
| **PBF** | `4_XPBD_Fluids.pdf` | Macklin & Müller 2013, *Position Based Fluids* (despite the file name) |
| **Tutorial** | `5_PBDTutorial2017-CourseNotes.pdf` | Bender, Müller & Macklin 2017, *A Survey on Position Based Dynamics* |
| **Flex** | `6_flex.pdf` | Macklin et al. 2014, *Unified Particle Physics for Real-Time Applications* |

## Design principles

These decisions apply to every phase.

1. **XPBD with small steps.** Each frame step is split into n substeps with one iteration each
   (SmallSteps Alg. 1, Eq. 7–8). Constraints use compliance α instead of PBD stiffness k (XPBD), so material
   parameters do not depend on the substep count. Iterations per substep stay configurable.
2. **Parallel Jacobi with constraint averaging and SOR.** Deltas are divided by the number of constraints
   per particle and scaled by ω (Flex Eq. 12–13). Constraint groups are applied one after another (Flex §4.3).
3. **One particle radius per solver** (Flex §3). This allows a uniform grid for neighbour search.
4. **Collision detection once per step**, with a margin. Neighbour lists are reused across all substeps
   (SmallSteps §4.2, Flex §9).
5. **Phase = group id + flags** (self-collide, fluid). The phase decides which contacts are generated (Flex §3).
6. **GPU data layout:** the neighbour grid sorts particle indices by cell (Flex §9); particle data keeps its slot
   (see the phase 2 notes). Contacts and density are solved per particle (gather, no atomics). Static constraints scatter with fixed-point `InterlockedAdd` (Flex Alg. 2/3).
7. **Dynamic particle allocation from the start.** Emitters, tearing and spawning need it.
8. **Assets vs. actors.** Expensive preprocessing (voxelization, SDF, cloth topology, tethers) is baked in the
   editor into ScriptableObjects. Actors only instantiate them at runtime.
9. **Rendering without readback.** Shaders read directly from solver buffers. CPU readback is optional
   (`AsyncGPUReadback`).
10. **Metal compatible.** No float atomics, no 64-bit atomics, wave intrinsics only as an optional fast path.

## Phases

### Phase 0: Blank slate and project skeleton ✅

- [x] Remove the old solver, keep papers, bunny model, checker material and camera controller
- [x] Folder layout with assembly definitions (`Runtime`, `Editor`, `Samples`, `Tests`)
- [x] Fixed-step clock with accumulator and a per-frame step limit
- [x] `Solver` component + `SolverCore` (usable without a GameObject, for tests)
- [x] Profiling scopes for CPU (`ProfilerMarker`) and GPU (`CustomSampler` in the command buffer)
- [x] Debug HUD for substeps, iterations, ω, pause/step and timings
- [x] Sample scene `Samples/Scenes/00_Empty.unity`

**Acceptance:** the empty sample scene runs, and EditMode tests compile and pass.

**Note:** the HUD's GPU time needs `SystemInfo.supportsGpuRecorder`. On macOS (Metal) it is false
and the HUD shows no GPU time; measure GPU cost there with a Metal frame capture in Xcode.

### Phase 1: Solver core ✅

- [x] Particle buffers (x, v, inverse mass, phase, previous position); predict → solve → update velocity per substep
- [x] Distance constraint with XPBD compliance and damping (XPBD Eq. 18, 26)
- [x] Attachments through inverse mass 0 (PBD §3.6)
- [x] Ground plane as the first collider; limit the separation speed of overlapping particles (SmallSteps Eq. 10)
- [x] Instanced sphere rendering straight from the particle buffer
- [x] Simulate in solver-local space near the origin (float32 limits, SmallSteps §7)
- [x] Dynamic particle allocation (fixed-capacity pool, stable slots, active slot list)
- [x] Sample scene `Samples/Scenes/01_Chains.unity`

**Acceptance (automated tests):**
- [x] Harmonic oscillator (XPBD Fig. 2): matches the implicit Euler reference to < 2·10⁻⁴, independent of the
  iteration count; the error against the analytic solution drops from 0.47 to 0.28 to 0.09 with 4, 16 and 64 substeps
- [x] Hanging chain (SmallSteps Fig. 3): n substeps stretch the chain n times less than n iterations
  (ratio 10.0 for n = 10, 19.7 for n = 20)

**Notes:**
- Velocities are updated as v = ṽ + (x − x̃)/Δt instead of (x − xₙ)/Δt. Both are equal in exact arithmetic, but the
  second form loses float32 precision away from the origin and the error compounds every substep. A free fall
  starting at 10 m with 20 substeps is off by 2.4 cm after 0.5 s with the old form (float32 emulation, which
  matched the GPU bit for bit at 4 substeps) and by 3.5 µm with the new one (measured on the GPU).
- Distance constraint deltas are accumulated in 2²⁴ fixed point per metre (resolution 6·10⁻⁸ m).
- With constraint averaging, the stored λ is larger than the impulse actually applied to particles with several
  constraints. Force estimates (SmallSteps Fig. 4) and tearing in phase 4 must account for this.

### Phase 2: Neighbour search, particle contacts, friction → granular materials ✅

- [x] Sorted hash grid (Flex §9): unbounded domain, integer cell coordinates hashed into a fixed-size table sized by
  the particle capacity; counting sort with a GPU prefix sum, cell start/end, neighbour lists with margin
- [ ] Physical particle reordering by cell (deferred, see notes)
- [x] Contact constraint `|x_ij| − 2r ≥ 0` (Flex Eq. 22) with phase filtering, solved per particle (gather)
- [x] Position-based static and kinetic friction (Flex Eq. 23–25), for particle contacts and the ground plane
- [x] Stack mass scaling (Flex Eq. 21), pulled forward from phase 5
- [x] Sample scene `Samples/Scenes/02_SandCastle.unity` (F toggles friction, R rebuilds)

**Acceptance:** sand castle keeps a steep angle of repose (Flex Fig. 11).
- [x] 1806 particles, 300 frames (`SandCastleTests`, bounds fixed before the first run): with friction the slope
  atan(H/R95) stays at 62.0° (bound ≥ 30°) and the pile is at rest (0.009 m/s, bound < 0.1 m/s); without friction it
  flows apart to 0.5° (bound < 15°). No NaN, no ground penetration, total energy never increases, largest pair
  overlap 0.12 mm. Stable for 900 frames with three different jitter seeds.
- [x] Contact and friction tests against values derived from the discrete update: Coulomb slide on the ground
  (0.508 m, expected 0.510 m), incline below and above the friction angle (2.413 m/s, expected 2.412 m/s), a column
  of ten particles at the Jacobi equilibrium (6.88 mm compression, expected 6.90 mm), mass-weighted separation with
  bounded speed, phase filter, neighbour lists equal to brute force in two clusters 9 km apart

**Notes:**
- **Friction anchors.** Measured per substep, the friction of a stack can only respond to the sideways push of the
  normal corrections one substep later; with Jacobi averaging only part of it is removed, the rest becomes velocity
  and is never restored. Stacks creep and every tested castle (8 to 64 substeps, also with μ = 2) collapsed within
  a few seconds. Contacts that already touched at the start of the step are now anchored at the step start, like
  the frictional attachment of SmallSteps Eq. 11, whose anchors are fixed when contacts are generated once per
  step. Contacts that form during the step keep the substep anchor, otherwise friction would undo the flight before
  a landing and throw particles backwards. The ground keeps the substep anchor: it is solved after the contacts and
  sees their push within the same substep. Side effect: when a slide on a resting particle contact ends, static
  friction pulls back by at most μs times the penetration depth (a fraction of a millimetre).
- **Tall stacks need substeps or mass scaling.** Jacobi propagates support one particle per substep, so a
  15-layer castle at 8 substeps is soft: the top falls about 3 cm into the stack, bounces, and the tilted columns
  are kicked sideways (Flex §5.2). The sample and the test use 16 substeps and stack mass scaling k = 5 /m. With the
  defaults (8 substeps, k = 0) the castle slumps to about 30° within ten seconds. Mass scaling above k ≈ 10 /m added
  energy and is not recommended. `stackMassScale` defaults to 0 because it breaks momentum conservation between
  particles at different heights.
- **Depenetration speed now defaults to 1 m/s** (was 10). Neighbour lists are built once per step, so particles
  that approach each other faster than the margin per step miss contacts and overlap. Resolving that at 10 m/s
  added energy: a frictionless collapse at 16 substeps gained 880 % energy and threw particles at 27 m/s. With
  1 m/s the energy never increases and the fastest particle stays below the free-fall speed.
- **Particle sleeping** (Flex Eq. 14) was tried against the remaining creep and rejected for now: resetting a
  particle to its step start while its neighbours moved creates overlap and visible popping.
- **No physical reordering.** The grid sorts slot indices; particle data stays in its stable slot. Reordering
  would need a remap of every constraint and actor on each sort, and its benefit (cache locality) cannot be
  measured here because Metal reports no GPU time to the solver. Revisit with a frame capture once scenes are large.
- **Neighbour lists** hold up to 64 entries per particle (256 B); the true count is stored, so an overflow is
  detectable. The margin is capped at 1.5 r, which keeps dense packings at about 32 candidates.
- A neighbour is accepted only from the grid cell it lies in, so cells that share a hash bucket list no pair twice.
- The order inside a hash bucket depends on GPU atomics, so runs are not bit-for-bit reproducible.

### Phase 3: Kinematic colliders ✅

- [x] Sphere, capsule, box and plane, evaluated analytically in the shape's frame
- [x] Triangle meshes as signed distance fields (PBF §8, Flex §9): `SdfBaker` computes exact distances to the
  triangles on the GPU with the sign from the generalized winding number; `SolverSdf` assets, editor menu
  **Assets → Unified Solver → Bake SDF**
- [ ] Convex hulls (deferred, see notes)
- [x] Friction against shapes (Flex Eq. 23–24, Tutorial 5.4.4); moving and rotating shapes carry particles through
  the motion of the surface point under the particle
- [x] `SolverColliderShape` + `SolverCore.SetColliders` for code, `SolverCollider` component for scenes (Sphere, Box
  and Capsule colliders, plane, SDF)
- [x] Colliders are one-way: they push particles but get no force back. Two-way coupling with Unity rigidbodies is
  deferred to phase 9.
- [x] Sample scene `Samples/Scenes/03_Colliders.unity`: rotating drum and sand poured onto the SDF bunny
  (F toggles friction, Space starts and stops the drum, R rebuilds)

**Acceptance:** granular material in a rotating drum.
- [x] `DrumTests` (bounds fixed before the first run): 938 particles in a drum of 48 boxes plus two end caps,
  R = 1.2 m, depth 0.8 m, ω = 0.75 rad/s (Froude number 0.07, rolling regime), 16 substeps, averaged over the
  fifth to ninth second of rotation. With friction the bed tilts by 44.0° and its centre of mass sits 43.9° towards
  the rising side (bounds ≥ 15° and ≥ 10°); without any friction both stay at 1.1° and 1.0° (bound ≤ 3°). Nothing
  escapes, no NaN, fastest particle 2.0 m/s (bound ωR + √(4gR) = 7.8 m/s).
- [x] Shape tests: particles overlapping a rotated sphere, capsule, box or plane are pushed to the surface plus r
  within 10⁻⁴ m in one substep, particles clear of the shape do not move. The baked unit cube matches the analytic
  box distance to 3·10⁻⁸ at every sample. The baked cube as a collider leaves particles exactly at r on its faces
  (bound 10⁻³ m) and at least 0.038 m (bound r − cell/2 = 0.019 m) near edges and corners. A particle on a box that
  starts moving at 1 m/s slips 0.1264 m before it sticks (discrete prediction 0.1264 m, continuous 0.1274 m, bound
  2 %) and then moves at 1.0000 m/s; without friction it stays in place.
- [x] Play mode: 3000 particles poured onto the bunny; none inside it (closest 0.0499 m for r = 0.05 m), none below
  the ground, no NaN.

**Notes:**
- **Shapes are solved after the particle contacts and before the ground**, Gauss-Seidel over all shapes per
  particle, so a particle pressed against a wall ends each substep outside it. Overlap that existed at the start of
  a substep is removed at most at `maxDepenetrationSpeed`, as for the ground.
- **Moving shapes.** `SetColliders` takes the pose at the end of the frame; the previous pose is remembered by id
  and the substeps interpolate linearly (position) and with nlerp (rotation). A new id starts at rest. Friction acts
  on the particle's motion relative to the surface point under it, which is what lets the drum lift the sand. When
  the solver drops steps, a shape still covers its whole frame motion in the steps that run, so it moves faster
  than the particles see; the sample drives the drum with simulated time for that reason.
- **The drum angle is at the upper end of real drums** (30–40° for dry sand). Particles cannot roll (no rotational
  degree of freedom, like infinite rolling resistance) and the friction of the end caps, 8 diameters apart, adds to
  it: with frictionless caps the same drum tilts 35.9°, with twice the depth 40.5°.
- **SDF in a structured buffer, not a 3D texture.** All fields share one buffer (offset per field), trilinear
  interpolation is done in the shader at full float precision (texture filtering weights have only about 8 bits),
  and no texture array of mixed sizes is needed. The normal is the central-difference gradient with half a cell
  step. One projection along the gradient resolves shallow overlap; a particle deep inside, on the medial axis,
  would need several. Per substep a particle moves far less than a cell, so this does not occur in practice.
- **SDF bake** is brute force on the GPU (every sample against every triangle, 1024 triangles per dispatch): the
  bunny (30 338 triangles, 73×73×59 samples) takes 0.7 s. The winding number makes the sign robust for small holes.
- **Convex hulls deferred.** Boxes, capsules and SDFs cover the samples and the planned acceptance tests; a convex
  hull is an SDF special case and can follow when a scene needs many cheap convex shapes.
- `SolverCollider` reads Unity's Sphere, Box and Capsule colliders (with scale); for a mesh, bake an SDF. A
  non-uniform scale on a sphere, capsule or SDF uses the largest axis.

### Phase 4: Ropes and cloth

- Rope as a particle chain with stretch and bending, rendered as an extruded tube (Flex §8)
- Cloth from arbitrary meshes: stretch and bending (PBD §4.1), tethers / long range attachments
  (Flex §8, Tutorial 5.6)
- Self-collision through the particle contacts from phase 2
- Constraint force from λ → breakable constraints and tearing (XPBD §4.1, PBD §5)
- Aerodynamic lift and drag per triangle (Flex §8)
- Inflatables: cloth + global volume constraint (PBD §4.4, XPBD §6.5), the first global GPU reduction

**Acceptance:**
- Flag in the wind (Flex Fig. 17)
- Hanging cloth behaves the same at 20/40/80 substeps (XPBD Fig. 6)
- Cloth draped over the bunny (SmallSteps Fig. 1)

### Phase 5: Rigid and soft bodies through shape matching

- Editor baking: solid voxelization of a mesh; per particle rest offset plus SDF value and gradient (Flex §5, §5.1)
- Shape matching with a parallel reduction per body and polar decomposition (Flex Eq. 15–16).
  The body transform is written to a buffer and the mesh is rendered with instancing.
- SDF contacts against interlocking, with the boundary particle special case (Flex Eq. 17–20)
- Mass scaling e^(−kh) for stable stacks (Flex Eq. 21): available since phase 2 as `stackMassScale`; tune it for
  rigid stacks
- Soft bodies through stiffness < 1 and plasticity (Flex §5.3, Tutorial 5.11.5);
  later region-based shape matching (Tutorial 5.11.2)

**Acceptance:**
- A 1×1×10 stack comes to rest quickly (Flex Fig. 10)
- Pile of 1000 non-convex objects (Flex Fig. 9)

### Phase 6: Fluids (PBF) and fluid–solid coupling

- Density constraint with Poly6 and Spiky kernels, solved in two passes (λ, then Δx) (PBF Eq. 1–12)
- Further PBF building blocks:
  - regularization ε (PBF Eq. 11)
  - unilateral density constraint (Flex Eq. 26)
  - s_corr against clustering (PBF Eq. 13–14)
  - XSPH viscosity (PBF Eq. 17)
  - vorticity confinement (PBF Eq. 15–16)
- Coupling with solids:
  - solid particles contribute to the density with factor s (Flex Eq. 27)
  - buoyancy from mass ratios (Flex §7.1.1)
  - immiscible multi-phase fluids
- Emitters and drains (use the dynamic allocation from principle 7)
- ⚠️ Cohesion and surface tension (Akinci et al. 2013) are **not** covered by the papers here

**Acceptance:**
- Dam break / bunny drop (PBF Fig. 3)
- Buoyancy (Flex Fig. 12)
- Rayleigh–Taylor instability (Flex Fig. 13)
- Water balloons: cloth + fluid + tearing (Flex Fig. 18)

### Phase 7: Fluid rendering

- Screen-space fluid as a URP render feature: ellipsoid splatting with anisotropy (Yu & Turk 2013),
  smoothing (van der Laan et al. 2009), thickness and refraction
- ⚠️ The papers only reference these methods (PBF §7); details need additional literature

### Phase 8: Gases and diffuse particles

- Smoke in closed domains and as open plumes:
  - drag force (Flex Eq. 29)
  - passive smoke particles advected through the velocity field (Flex Eq. 28)
  - baroclinic turbulence (Flex Eq. 30–32)
- The same marker particles for spray and foam
- Rendering as depth-sorted point sprites, light scattering through a shadow map (Flex §7.2.4)

**Acceptance:**
- Rising smoke plume (Flex Fig. 14)
- Smoke interacting with cloth (Flex Fig. 16)

### Phase 9: Polish and extensions

- Particle sleeping (Flex Eq. 14), without the popping seen in phase 2; pre-stabilization (Flex §4.4) only if
  needed
- Oriented particles and ellipsoid collision (Tutorial 5.11.4)
- Tetrahedral FEM / strain based dynamics (Tutorial 5.8)
- Cosserat rods for torsion (Tutorial 5.8.3)
- Graph coloring instead of atomics where it pays off (Tutorial 6.1)
- Two-way coupling with Unity rigidbodies via the impulse mΔx/Δt (PBD §4.2), deferred from phase 3

**Acceptance (showcase):** bunnies parachute into a pool of water (Flex Fig. 1).

## Why this order

- **Phase 1:** the core decides the stability of everything that follows, so it is pinned down with analytic tests first.
- **Phase 2:** every material collides. Granular materials come almost for free.
- **Cloth before rigid bodies:** fixed topology is the simpler case. λ, tearing and the global reduction are
  established here and reused later.
- **Rigid bodies before fluids:** fluid–solid coupling and buoyancy need rigid bodies.
- **Gases last:** they are PBF with different parameters and additional forces.

## Known limitations (from the papers)

- **Shape matching** converges more slowly the more particles a body has; buoyancy is therefore not
  physically accurate (Flex §11).
- **Fixed radius:** the size ratio between the smallest and largest feature is about 1:10 (Flex §5).
- **Collision detection once per step:** fast objects can miss contacts, so the margin is exposed as a parameter.
  Missed contacts are resolved at the depenetration speed in the next step.
- **Jacobi stacks** are soft at low substep counts: support travels one particle per substep (Flex §5.2). Tall
  piles need more substeps or stack mass scaling.
- **Particles do not rotate**, so granular piles and drums behave like grains with high rolling resistance.

## Project layout

Folders appear once they have content.

```
Assets/unified-solver/
  Papers/       reference papers
  Runtime/      solver library (UnifiedSolver.Runtime)
    Core/         solver, core, settings, clock, profiling, GPU prefix sum
    Collision/    neighbour grid, collider shapes, SDF asset and baker
    Particles/    particle state, phase, slot allocator
    Constraints/  constraint types and their GPU storage
    Rendering/    particle renderer
    Shaders/      HLSL includes; Resources/UnifiedSolver/ holds the shaders loaded at runtime
    Diagnostics/  debug HUD
  Editor/       editor tooling (UnifiedSolver.EditorTools)
  Samples/      sample scenes, scripts, models, materials (UnifiedSolver.Samples)
  Tests/        EditMode tests (UnifiedSolver.Tests.EditMode)
```

Planned for later phases: `Runtime/Actors`, `Runtime/Assets`.
