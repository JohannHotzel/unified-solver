using System;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// Global solver parameters. One step of <see cref="timeStep"/> runs collision detection once and is then
    /// split into <see cref="substeps"/> substeps (Small Steps, Macklin et al. 2019), each running
    /// <see cref="iterations"/> constraint iterations. All positions and directions are in solver space.
    /// </summary>
    [Serializable]
    public sealed class SolverSettings
    {
        public const float MinTimeStep = 1e-4f;
        public const float MaxTimeStep = 0.1f;
        public const int MaxSubsteps = 128;
        public const int MaxIterations = 32;
        public const float MinRelaxation = 1f;
        public const float MaxRelaxation = 2f;
        public const int MaxStepsLimit = 8;
        // Neighbour lists take 384 bytes per particle, so 1M particles already need 384 MB for them.
        public const int MaxParticleCapacity = 1 << 20;
        public const float MinParticleRadius = 1e-3f;
        public const float MaxParticleRadius = 1f;
        public const float MaxDepenetrationSpeedLimit = 1000f;
        public const float MaxCollisionMargin = 1.5f;
        public const float MaxFriction = 2f;
        public const float MaxStackMassScale = 100f;
        public const float MaxDamping = 100f;
        public const float MaxFluidViscosity = 1f;
        public const float MaxVorticityConfinement = 100f;
        public const float MaxSurfaceTension = 100f;
        public const float MaxAdhesion = 100f;
        public const float MaxArtificialPressure = 1f;
        public const float MaxSolidPressure = 4f;
        public const float MaxFluidRelaxation = 10f;
        public const float MaxFluidExpansionTime = 1f;
        public const float MaxGasBuoyancy = 10f;
        public const float MaxGasCooling = 100f;
        public const float MaxGasDrag = 1000f;
        public const float MaxGasTurbulence = 1000f;
        // AdvectDiffuse runs one thread per diffuse particle in a one-dimensional dispatch of at most 65535 groups.
        public const int MaxDiffuseParticleCapacity = 1 << 21;

        /// <summary>Kernel radius of the fluid in particle radii: h = 2 d for the rest spacing d = 2r (Akinci §4).</summary>
        public const float FluidKernelRadiusFactor = 4f;

        public const float DefaultMaxDepenetrationSpeed = 1f;

        static readonly Vector3 DefaultGravity = new(0f, -9.81f, 0f);

        /// <summary>Default time step in seconds; all sample scenes use it.</summary>
        public const float DefaultTimeStep = 0.02f;

        [Header("Time stepping")]
        [Tooltip("Fixed simulation step in seconds. Collision detection runs once per step, followed by all substeps.")]
        [Range(MinTimeStep, MaxTimeStep)]
        public float timeStep = DefaultTimeStep;

        [Tooltip("Substeps per step. More substeps are more effective than more iterations (Small Steps).")]
        [Range(1, MaxSubsteps)]
        public int substeps = 10;

        [Tooltip("Constraint iterations per substep. 1 is the Small Steps default. Fluids need substeps × iterations of " +
            "at least about 6 at 0.02 s, deep ones more: 3 × 2 and 10 × 1 hold water of 20 layers, 20 × 2 of 45.")]
        [Range(1, MaxIterations)]
        public int iterations = 1;

        [Tooltip("Successive over-relaxation factor ω applied to averaged Jacobi updates (Flex Eq. 13).")]
        [Range(MinRelaxation, MaxRelaxation)]
        public float relaxation = 1f;

        [Tooltip("Maximum number of steps per rendered frame. Time beyond that is dropped to avoid a spiral of death.")]
        [Range(1, MaxStepsLimit)]
        public int maxStepsPerFrame = 2;

        [Header("Particles")]
        [Tooltip("Size of the particle pool. Read when the solver is created; changes apply after re-enabling it.")]
        [Min(1)]
        public int maxParticles = 65536;

        [Tooltip("Size of the pool of diffuse particles: smoke drawn as points that the fluid carries along " +
            "(Flex §7.2.1). When it is full, new ones replace the oldest. Read when the solver is created.")]
        [Min(0)]
        public int maxDiffuseParticles = 65536;

        [Tooltip("Radius of every particle in metres. One radius per solver keeps neighbour search simple (Flex §3).")]
        [Range(MinParticleRadius, MaxParticleRadius)]
        public float particleRadius = 0.05f;

        [Header("Forces and collision")]
        [Tooltip("Gravity in solver space, in m/s².")]
        public Vector3 gravity = DefaultGravity;

        [Tooltip("Velocity of the air in m/s, in solver space. Acts on triangle meshes with drag or lift (Flex §8).")]
        public Vector3 wind = Vector3.zero;

        [Tooltip("Viscous damping of all particle velocities in 1/s, like NVIDIA Flex's damping parameter: " +
            "v ← v·e^(−damping·Δt) every substep. It leaves resting states unchanged, unlike constraint damping, " +
            "which with one iteration per substep also makes compliant constraints sag more.")]
        [Range(0f, MaxDamping)]
        public float damping = 0f;

        [Tooltip("Collide particles with the plane y = 0 of the solver space.")]
        public bool groundPlane = true;

        // 1 m/s by default: overlap that is resolved faster turns into visible popping. Overlap also appears when a
        // contact was missed because particles approached each other by more than the collision margin within one
        // step; resolving it at 10 m/s added energy to fast granular flows.
        [Tooltip("Speed in m/s at which overlap that exists at the start of a substep is resolved (Small Steps Eq. 10). " +
            "Small values separate overlapping particles gently.")]
        [Min(0f)]
        public float maxDepenetrationSpeed = DefaultMaxDepenetrationSpeed;

        [Tooltip("Extra search distance for particle contacts, in particle radii. Neighbours are found once per step " +
            "at the positions predicted for its end and reused by all substeps, so the margin must cover how far " +
            "the constraints move two particles towards each other within one step (Flex §9, Small Steps §4.2).")]
        [Range(0f, MaxCollisionMargin)]
        public float collisionMargin = 0.5f;

        [Tooltip("Static friction coefficient μs for particle contacts and the ground (Flex Eq. 24).")]
        [Range(0f, MaxFriction)]
        public float staticFriction = 0.5f;

        [Tooltip("Kinetic friction coefficient μk for particle contacts and the ground (Flex Eq. 24).")]
        [Range(0f, MaxFriction)]
        public float dynamicFriction = 0.4f;

        [Tooltip("Stack mass scaling k in 1/m (Flex Eq. 21). During contact handling a particle lower by dh acts " +
            "heavier by e^(k dh), which makes piles and stacks stiffer at the same substep count. 0 disables it.")]
        [Range(0f, MaxStackMassScale)]
        public float stackMassScale = 0f;

        [Header("Fluids")]
        [Tooltip("XSPH viscosity c (PBF Eq. 17): the fraction by which a fluid particle's velocity is blended " +
            "towards that of its neighbours per 1/60 s, converted to the substep so it does not depend on the substep " +
            "count. PBF uses 0.01.")]
        [Range(0f, MaxFluidViscosity)]
        public float fluidViscosity = 0.01f;

        [Tooltip("Vorticity confinement ε in m/s (PBF Eq. 15–16): adds back swirling motion that the solver damps. " +
            "It adds energy; 0 disables it.")]
        [Range(0f, MaxVorticityConfinement)]
        public float vorticityConfinement = 0f;

        [Tooltip("Surface tension γ of Akinci et al. 2013 (Eq. 1–5): cohesion between particles of one fluid plus a " +
            "term that minimises the surface area. The paper uses 1 for water at millimetre scale; at the scale of " +
            "centimetre particles smaller values look like water. 0 disables it.")]
        [Range(0f, MaxSurfaceTension)]
        public float surfaceTension = 0f;

        [Tooltip("Adhesion β of fluids to solid particles (Akinci et al. 2013, Eq. 6–7), acting on both. β ≈ γ is " +
            "moderately hydrophilic, 0 lets the fluid run off.")]
        [Range(0f, MaxAdhesion)]
        public float adhesion = 0f;

        [Tooltip("Artificial pressure k (PBF Eq. 13–14), a repulsion between close fluid particles against " +
            "clustering. The unilateral density constraint and the surface tension already prevent clustering, so " +
            "it is off by default; PBF uses 0.1.")]
        [Range(0f, MaxArtificialPressure)]
        public float artificialPressure = 0f;

        [Tooltip("Weight s of solid particles in the fluid density (Flex Eq. 27). 1 for solids sampled at the fluid's " +
            "spacing 2r; below 1 for denser samplings.")]
        [Range(0f, MaxSolidPressure)]
        public float solidPressure = 1f;

        [Tooltip("Constraint force mixing ε of the density constraint (PBF Eq. 10–11), as a fraction of the " +
            "denominator of a particle at rest density. It softens the constraint slightly and keeps the Jacobi " +
            "iteration from overshooting.")]
        [Range(0f, MaxFluidRelaxation)]
        public float fluidRelaxation = 0.01f;

        [Tooltip("Time in seconds over which strongly compressed fluid expands again. At 0 it expands at once, and " +
            "the shorter the substeps, the harder that throws particles away. Longer times leave deep fluid a little " +
            "more compressed.")]
        [Range(0f, MaxFluidExpansionTime)]
        public float fluidExpansionTime = 0.02f;

        [Header("Gases")]
        [Tooltip("Upward acceleration of hot gas in units of gravity (Flex §7.2.1 reduces the gravity of gas " +
            "particles by a parameter α). A gas particle at temperature T feels −b·T times gravity: cold gas floats " +
            "where it is, hot gas rises. 1 is smoke about twice as hot as the air around it. Negative values make a " +
            "heavy gas that sinks.")]
        [Range(-MaxGasBuoyancy, MaxGasBuoyancy)]
        public float gasBuoyancy = 0.5f;

        [Tooltip("Rate in 1/s at which gas loses its temperature, T ← T·e^(−rate·Δt). 0 keeps it hot.")]
        [Range(0f, MaxGasCooling)]
        public float gasCooling = 0f;

        [Tooltip("Drag k in 1/s of gas against the air around it (Flex Eq. 29): its velocity relaxes towards the " +
            "wind at the rate k·(1 − ρ/ρ0), so only gas at a free surface feels it. Diffuse particles away from any " +
            "fluid relax towards the wind at the full rate. Flex uses 50.")]
        [Range(0f, MaxGasDrag)]
        public float gasDrag = 50f;

        [Tooltip("Baroclinic turbulence β in 1/s (Flex Eq. 30–32): where hot gas borders cold gas or free air, " +
            "gravity winds up vortices that then drive the flow, rolling up the edges of a rising plume. Flex " +
            "combines it with a high drag. 0 disables it.")]
        [Range(0f, MaxGasTurbulence)]
        public float gasTurbulence = 0f;

        [Tooltip("Cohesion γ between gas particles: the cohesion force of Akinci et al. 2013 (Eq. 1–2) that liquids " +
            "get from Surface Tension, without its surface-area term, which would push a gas surface apart. Weak " +
            "cohesion keeps an open plume dense enough to carry its smoke (Flex §7.2.2). The force scales with the " +
            "gas's density: at 1.2 kg/m³ it pulls a flat surface inwards with about 0.07·γ m/s². 0 disables it.")]
        [Range(0f, MaxSurfaceTension)]
        public float gasCohesion = 0f;

        [Header("Spray, foam and bubbles")]
        public FoamSettings foam = new();

        /// <summary>Length of one substep in seconds.</summary>
        public float SubstepDeltaTime => timeStep / substeps;

        /// <summary>
        /// Distance below which two particles become contact candidates for a whole step, measured at the positions
        /// predicted for its end.
        /// </summary>
        public float ContactSearchRadius => particleRadius * (2f + collisionMargin);

        /// <summary>Kernel radius h of the fluid density and forces: 4r, twice the rest spacing (Akinci §4).</summary>
        public float FluidKernelRadius => FluidKernelRadiusFactor * particleRadius;

        /// <summary>
        /// Distance below which a pair with a fluid particle becomes a neighbour for a whole step, measured at the
        /// positions predicted for its end.
        /// </summary>
        public float FluidSearchRadius => particleRadius * (FluidKernelRadiusFactor + collisionMargin);

        /// <summary>Clamps all values into their valid ranges. NaN or infinity falls back to the default.</summary>
        public void Validate()
        {
            timeStep = float.IsNaN(timeStep) ? DefaultTimeStep : Mathf.Clamp(timeStep, MinTimeStep, MaxTimeStep);
            substeps = Mathf.Clamp(substeps, 1, MaxSubsteps);
            iterations = Mathf.Clamp(iterations, 1, MaxIterations);
            relaxation = float.IsNaN(relaxation) ? 1f : Mathf.Clamp(relaxation, MinRelaxation, MaxRelaxation);
            maxStepsPerFrame = Mathf.Clamp(maxStepsPerFrame, 1, MaxStepsLimit);
            maxParticles = Mathf.Clamp(maxParticles, 1, MaxParticleCapacity);
            maxDiffuseParticles = Mathf.Clamp(maxDiffuseParticles, 0, MaxDiffuseParticleCapacity);
            particleRadius = float.IsNaN(particleRadius)
                ? 0.05f
                : Mathf.Clamp(particleRadius, MinParticleRadius, MaxParticleRadius);
            if (!IsFinite(gravity))
                gravity = DefaultGravity;
            if (!IsFinite(wind))
                wind = Vector3.zero;
            damping = float.IsNaN(damping) ? 0f : Mathf.Clamp(damping, 0f, MaxDamping);
            maxDepenetrationSpeed = float.IsNaN(maxDepenetrationSpeed)
                ? DefaultMaxDepenetrationSpeed
                : Mathf.Clamp(maxDepenetrationSpeed, 0f, MaxDepenetrationSpeedLimit);
            collisionMargin = float.IsNaN(collisionMargin) ? 0.5f : Mathf.Clamp(collisionMargin, 0f, MaxCollisionMargin);
            staticFriction = float.IsNaN(staticFriction) ? 0.5f : Mathf.Clamp(staticFriction, 0f, MaxFriction);
            dynamicFriction = float.IsNaN(dynamicFriction) ? 0.4f : Mathf.Clamp(dynamicFriction, 0f, MaxFriction);
            stackMassScale = float.IsNaN(stackMassScale) ? 0f : Mathf.Clamp(stackMassScale, 0f, MaxStackMassScale);
            fluidViscosity = Clamp(fluidViscosity, 0f, MaxFluidViscosity, 0.01f);
            vorticityConfinement = Clamp(vorticityConfinement, 0f, MaxVorticityConfinement, 0f);
            surfaceTension = Clamp(surfaceTension, 0f, MaxSurfaceTension, 0f);
            adhesion = Clamp(adhesion, 0f, MaxAdhesion, 0f);
            artificialPressure = Clamp(artificialPressure, 0f, MaxArtificialPressure, 0f);
            solidPressure = Clamp(solidPressure, 0f, MaxSolidPressure, 1f);
            fluidRelaxation = Clamp(fluidRelaxation, 0f, MaxFluidRelaxation, 0.01f);
            fluidExpansionTime = Clamp(fluidExpansionTime, 0f, MaxFluidExpansionTime, 0.02f);
            gasBuoyancy = Clamp(gasBuoyancy, -MaxGasBuoyancy, MaxGasBuoyancy, 0.5f);
            gasCooling = Clamp(gasCooling, 0f, MaxGasCooling, 0f);
            gasDrag = Clamp(gasDrag, 0f, MaxGasDrag, 50f);
            gasTurbulence = Clamp(gasTurbulence, 0f, MaxGasTurbulence, 0f);
            gasCohesion = Clamp(gasCohesion, 0f, MaxSurfaceTension, 0f);
            foam ??= new FoamSettings();
            foam.Validate();
        }

        static bool IsFinite(Vector3 v) => float.IsFinite(v.x) && float.IsFinite(v.y) && float.IsFinite(v.z);

        static float Clamp(float value, float min, float max, float fallback) =>
            float.IsNaN(value) ? fallback : Mathf.Clamp(value, min, max);
    }
}
