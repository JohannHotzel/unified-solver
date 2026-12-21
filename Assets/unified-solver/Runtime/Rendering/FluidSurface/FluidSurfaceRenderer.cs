using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver.Rendering
{
    /// <summary>
    /// Draws the fluid particles of the solver on this GameObject as a smooth liquid surface (PBF §7): anisotropic
    /// ellipsoids (Yu &amp; Turk 2010) splatted into a depth buffer, smoothed by curvature flow and shaded with
    /// refraction, absorption by thickness and Fresnel reflection (van der Laan et al. 2009). Works with the Universal
    /// Render Pipeline: the pass is added to every game and scene view camera, no renderer feature is needed. Set the
    /// <see cref="ParticleRenderer"/> of the solver to <see cref="ParticleRenderer.Filter.AllButFluid"/> so the
    /// particles are not drawn twice.
    /// </summary>
    [DisallowMultipleComponent]
    [RequireComponent(typeof(Solver))]
    [AddComponentMenu("Unified Solver/Fluid Surface Renderer")]
    public sealed class FluidSurfaceRenderer : MonoBehaviour
    {
        [SerializeField]
        FluidSurfaceSettings settings = new();

        [Tooltip("Appearance of the fluid of particular particle groups; every other fluid uses the appearance in the " +
            "settings. Up to eight entries are used.")]
        [SerializeField]
        List<FluidGroupAppearance> groupAppearances = new();

        Solver solver;
        FluidAnisotropy anisotropy;
        CommandBuffer commands;
        bool ready;

        public FluidSurfaceSettings Settings => settings;

        /// <summary>Appearance per particle group. Changes apply from the next frame.</summary>
        public List<FluidGroupAppearance> GroupAppearances => groupAppearances;

        void OnEnable()
        {
            solver = GetComponent<Solver>();
            anisotropy = new FluidAnisotropy();
            commands = new CommandBuffer { name = "UnifiedSolver.FluidAnisotropy" };
            ready = false;
            FluidSurfaceRendering.Register(this);
        }

        void OnDisable()
        {
            FluidSurfaceRendering.Unregister(this);
            anisotropy?.Dispose();
            anisotropy = null;
            commands?.Release();
            commands = null;
            ready = false;
        }

        void LateUpdate()
        {
            // After the solver stepped in Update: the kernels follow this frame's positions.
            ready = false;
            SolverCore core = solver.Core;
            // Gas is no liquid: it is drawn by its smoke.
            if (core == null || core.FluidParticleCount == core.GasParticleCount || core.ActiveCount == 0)
                return;
            commands.Clear();
            anisotropy.Record(commands, core, settings);
            Graphics.ExecuteCommandBuffer(commands);
            ready = true;
        }

        internal bool TryGetSource(out FluidSurfaceSource source)
        {
            source = default;
            SolverCore core = solver != null ? solver.Core : null;
            if (!ready || core == null || core.IsDisposed || anisotropy?.Ellipsoids == null)
                return false;
            source = new FluidSurfaceSource
            {
                core = core,
                ellipsoids = anisotropy.Ellipsoids,
                solverToWorld = transform.localToWorldMatrix,
                settings = settings,
                groupAppearances = groupAppearances,
            };
            return true;
        }
    }
}
