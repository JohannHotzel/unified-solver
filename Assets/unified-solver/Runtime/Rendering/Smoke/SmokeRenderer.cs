using UnityEngine;

namespace UnifiedSolver.Rendering
{
    /// <summary>
    /// Draws the diffuse particles of the solver on this GameObject as smoke (Flex §7.2.4): sorted back to front and
    /// drawn as sprites that grow and fade over their lifetime, lit by the main light through a shadow map of the
    /// smoke. Works with the Universal Render Pipeline: the pass is added to every game and scene view camera after
    /// the transparent objects, no renderer feature is needed. Gas is drawn by its smoke only: set the
    /// <see cref="ParticleRenderer"/> of the solver to <see cref="ParticleRenderer.Filter.AllButFluid"/>.
    /// </summary>
    [DisallowMultipleComponent]
    [RequireComponent(typeof(Solver))]
    [AddComponentMenu("Unified Solver/Smoke Renderer")]
    public sealed class SmokeRenderer : MonoBehaviour
    {
        [SerializeField]
        SmokeSettings settings = new();

        Solver solver;

        public SmokeSettings Settings => settings;

        void OnEnable()
        {
            solver = GetComponent<Solver>();
            SmokeRendering.Register(this);
        }

        void OnDisable()
        {
            SmokeRendering.Unregister(this);
        }

        internal bool TryGetSource(out SmokeRenderSource source)
        {
            source = default;
            SolverCore core = solver != null ? solver.Core : null;
            if (core == null || core.IsDisposed || core.DiffuseParticleCapacity == 0 || !core.HasDiffuseParticles)
                return false;
            source = new SmokeRenderSource
            {
                core = core,
                solverToWorld = transform.localToWorldMatrix,
                settings = settings,
            };
            return true;
        }
    }
}
