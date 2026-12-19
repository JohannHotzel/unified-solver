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
3. To add a solver to your own scene: **GameObject → Unified Solver → Solver**. This creates a `Solver` and a
   `ParticleRenderer`. Add **Unified Solver → Solver Debug HUD** for statistics and live parameters (toggle with F1).

Particles live in the space of the solver's transform. Cloth and ropes have components (below); anything else is
built from particles and constraints through `Solver.Core`:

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

## Cloth and ropes

Add **Unified Solver → Cloth** to a child of a solver. It turns a mesh into cloth: every distinct vertex
position becomes a particle (seams are welded), every edge a stretch constraint and every pair of triangles a
bending constraint. Without a mesh it uses a 1 × 1 m grid; `ClothMeshes.Grid` and `ClothMeshes.Icosphere` create
suitable meshes in code. Pin regions (boxes in mesh space) hold vertices in place and follow the transform. The
settings cover areal density, stretch and bending compliance (0 = inextensible), tethers to the pins, self-collision,
air drag and lift (with `SolverSettings.wind`) and, for closed meshes, a pressure: the enclosed volume is held at
pressure × rest volume, so 1 keeps the volume and larger values inflate the skin.

Add **Unified Solver → Rope** for a rope between two points: a chain of particles with stretch links and
bending struts, optionally pinned at either end and with a weight at the end. A break force above 0 lets links snap
when they are overloaded for about a time step (`LinksBroken` reports them); a rope's links break one per step.

Both draw themselves with the lit URP shader `SolverMesh` (colour, texture, specular, shadows) straight from the
solver's buffers. Under the hood they use `ClothInstance` and `RopeInstance`, which also work on a bare `SolverCore`.

Tips:
- **Substeps.** Constraints are solved with Gauss-Seidel over graph colours, so stiff cloth works at moderate substep
  counts, but a stiff edge under a force F still stretches by about F h² / m per substep. Light cloth under large
  loads needs more substeps (the sample's cloth uses 48).
- **Damping.** `SolverSettings.damping` damps all velocities (1/s) and stands in for the internal friction of fabric;
  it does not change resting shapes, unlike the damping in the cloth and rope settings.
- **Resolution.** Particles cover the surface only if mesh edges are at most 2 × the particle radius.
- **Keep scenes near the solver's origin**: float precision limits how still a resting cloth can be far away.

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
