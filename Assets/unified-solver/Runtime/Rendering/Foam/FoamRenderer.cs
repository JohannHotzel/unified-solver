using System;
using UnityEngine;

namespace UnifiedSolver.Rendering
{
    /// <summary>How spray, foam and bubbles look.</summary>
    [Serializable]
    public sealed class FoamAppearance
    {
        public Color color = Color.white;

        [Tooltip("Opacity of a single particle; dense foam is made of many.")]
        [Range(0f, 1f)]
        public float opacity = 0.6f;

        [Tooltip("Radius of the largest droplets and bubbles in particle radii of the solver.")]
        [Range(0.01f, 1f)]
        public float size = 0.25f;

        [Tooltip("Exposure time in seconds: fast droplets are drawn as streaks of the way they go in it.")]
        [Range(0f, 0.05f)]
        public float streak = 0.008f;
    }

    /// <summary>
    /// Draws the spray, foam and bubbles of the solver on this GameObject (<see cref="FoamSettings"/>) as small soft
    /// sprites, lit and shadowed by the main light. Bubbles inside the liquid are drawn before a
    /// <see cref="FluidSurfaceRenderer"/>, so it refracts and tints them; foam and spray are drawn on top of it. Works with
    /// the Universal Render Pipeline; no renderer feature is needed.
    /// </summary>
    [DisallowMultipleComponent]
    [RequireComponent(typeof(Solver))]
    [AddComponentMenu("Unified Solver/Foam Renderer")]
    public sealed class FoamRenderer : MonoBehaviour
    {
        [SerializeField]
        FoamAppearance appearance = new();

        Solver solver;

        public FoamAppearance Appearance => appearance;

        void OnEnable()
        {
            solver = GetComponent<Solver>();
            if (solver.Settings.foam.maxParticles == 0)
                Debug.LogWarning($"FoamRenderer '{name}': the solver makes no foam; raise Max Particles under Foam.", this);
            FoamRendering.Register(this);
        }

        void OnDisable() => FoamRendering.Unregister(this);

        internal bool TryGetSource(out FoamRenderSource source)
        {
            SolverCore core = solver != null ? solver.Core : null;
            bool ready = core is { IsDisposed: false, HasFoam: true };
            source = ready
                ? new FoamRenderSource { core = core, solverToWorld = transform.localToWorldMatrix, appearance = appearance }
                : default;
            return ready;
        }
    }
}
