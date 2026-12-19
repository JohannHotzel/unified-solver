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
6. **GPU data layout:** particles are sorted by grid cell (Flex §9). Contacts and density are solved per
   particle (gather, no atomics). Static constraints scatter with fixed-point `InterlockedAdd` (Flex Alg. 2/3).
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

### Phase 2: Neighbour search, particle contacts, friction → granular materials

- Sorted hash grid (Flex §9): unbounded domain, integer cell coordinates hashed into a fixed-size table sized by
  the particle capacity; counting sort, cell start/end, particle reordering, neighbour lists with margin
- Contact constraint `|x_ij| − r ≥ 0` (Flex Eq. 22) with phase filtering
- Position-based static and kinetic friction (Flex Eq. 23–25)

**Acceptance:** sand castle keeps a steep angle of repose (Flex Fig. 11).

### Phase 3: Kinematic colliders

- Sphere, capsule, box and plane; then convex hull and triangle mesh / SDF as a 3D texture (Flex §9, PBF §8)
- Friction against shapes (Tutorial 5.4.4); moving colliders whose velocity feeds into friction
- Colliders are one-way: they push particles but get no force back. Two-way coupling with Unity rigidbodies is
  deferred to phase 9.

**Acceptance:** granular material in a rotating drum.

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
- Mass scaling e^(−kh) for stable stacks (Flex Eq. 21)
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

- Particle sleeping (Flex Eq. 14); pre-stabilization (Flex §4.4) only if needed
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

## Project layout

Folders appear once they have content.

```
Assets/unified-solver/
  Papers/       reference papers
  Runtime/      solver library (UnifiedSolver.Runtime)
    Core/         solver, core, settings, clock, profiling
    Particles/    particle state, phase, slot allocator
    Constraints/  constraint types and their GPU storage
    Rendering/    particle renderer
    Shaders/      HLSL includes; Resources/UnifiedSolver/ holds the shaders loaded at runtime
    Diagnostics/  debug HUD
  Editor/       editor tooling (UnifiedSolver.EditorTools)
  Samples/      sample scenes, scripts, models, materials (UnifiedSolver.Samples)
  Tests/        EditMode tests (UnifiedSolver.Tests.EditMode)
```

Planned for later phases: `Runtime/Collision`, `Runtime/Actors`, `Runtime/Assets`.
