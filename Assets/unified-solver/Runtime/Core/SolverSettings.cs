using System;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// Global solver parameters. One step of <see cref="timeStep"/> runs collision detection once and is then
    /// split into <see cref="substeps"/> substeps (Small Steps, Macklin et al. 2019), each running
    /// <see cref="iterations"/> constraint iterations.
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

        [Tooltip("Fixed simulation step in seconds. Collision detection runs once per step, followed by all substeps.")]
        [Range(MinTimeStep, MaxTimeStep)]
        public float timeStep = 1f / 60f;

        [Tooltip("Substeps per step. More substeps are more effective than more iterations (Small Steps).")]
        [Range(1, MaxSubsteps)]
        public int substeps = 8;

        [Tooltip("Constraint iterations per substep. 1 is the Small Steps default.")]
        [Range(1, MaxIterations)]
        public int iterations = 1;

        [Tooltip("Successive over-relaxation factor ω applied to averaged Jacobi updates (Flex Eq. 13).")]
        [Range(MinRelaxation, MaxRelaxation)]
        public float relaxation = 1f;

        [Tooltip("Maximum number of steps per rendered frame. Time beyond that is dropped to avoid a spiral of death.")]
        [Range(1, MaxStepsLimit)]
        public int maxStepsPerFrame = 2;

        /// <summary>Length of one substep in seconds.</summary>
        public float SubstepDeltaTime => timeStep / substeps;

        /// <summary>Clamps all values into their valid ranges. NaN falls back to the default.</summary>
        public void Validate()
        {
            timeStep = float.IsNaN(timeStep) ? 1f / 60f : Mathf.Clamp(timeStep, MinTimeStep, MaxTimeStep);
            substeps = Mathf.Clamp(substeps, 1, MaxSubsteps);
            iterations = Mathf.Clamp(iterations, 1, MaxIterations);
            relaxation = float.IsNaN(relaxation) ? 1f : Mathf.Clamp(relaxation, MinRelaxation, MaxRelaxation);
            maxStepsPerFrame = Mathf.Clamp(maxStepsPerFrame, 1, MaxStepsLimit);
        }
    }
}
