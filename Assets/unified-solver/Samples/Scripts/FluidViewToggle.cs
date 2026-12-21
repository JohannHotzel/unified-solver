using UnifiedSolver.Rendering;
using UnityEngine;
using UnityEngine.InputSystem;

namespace UnifiedSolver.Samples
{
    /// <summary>
    /// Shows the fluid of the given solvers either as a surface (<see cref="FluidSurfaceRenderer"/>) or as particles
    /// (<see cref="ParticleRenderer"/>), like PBF Fig. 1 (a) and (b). P switches between them; pause the solver in the
    /// HUD to compare both views of the same frame.
    /// </summary>
    public sealed class FluidViewToggle : MonoBehaviour
    {
        [SerializeField]
        Solver[] solvers;

        [Tooltip("Start with the surface. P switches to the particles and back.")]
        [SerializeField]
        bool surface = true;

        /// <summary>True: the surface is drawn; false: the particles.</summary>
        public bool Surface
        {
            get => surface;
            set
            {
                surface = value;
                Apply();
            }
        }

        void OnEnable() => Apply();

        void Update()
        {
            Keyboard keyboard = Keyboard.current;
            if (keyboard != null && keyboard.pKey.wasPressedThisFrame)
                Surface = !surface;
        }

        void Apply()
        {
            if (solvers == null)
                return;
            foreach (Solver solver in solvers)
            {
                if (solver == null)
                    continue;
                if (solver.TryGetComponent(out FluidSurfaceRenderer fluidSurface))
                    fluidSurface.enabled = surface;
                if (solver.TryGetComponent(out ParticleRenderer particles))
                    particles.enabled = !surface;
            }
        }
    }
}
