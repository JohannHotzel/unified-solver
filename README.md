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
3. To add a solver to your own scene: **GameObject → Unified Solver → Solver**. This creates a `Solver` and a
   `ParticleRenderer`. Add **Unified Solver → Solver Debug HUD** for statistics and live parameters (toggle with F1).

Particles live in the space of the solver's transform. Until actor components exist (phase 4), particles and
constraints are created through `Solver.Core`:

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
