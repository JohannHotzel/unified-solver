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
2. Open `Assets/unified-solver/Samples/Scenes/00_Empty.unity` and press Play.
3. To add a solver to your own scene: **GameObject → Unified Solver → Solver**.
   Add **Unified Solver → Solver Debug HUD** for statistics and live parameters (toggle with F1).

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
