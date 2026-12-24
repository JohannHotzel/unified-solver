using UnityEngine;
using UnityEngine.InputSystem;

namespace UnifiedSolver.Samples
{
    /// <summary>
    /// Phase 7 sample after PBF Fig. 1, "Bunny taking a bath": two dam breaks in a bathtub around the Stanford bunny,
    /// clear water from one end and dyed water from the other, drawn as a fluid surface
    /// (<see cref="Rendering.FluidSurfaceRenderer"/>) with a colour per fluid. P (a <see cref="FluidViewToggle"/>)
    /// shows the particles instead, R lets the water go again.
    /// The solver runs steps of 0.02 s with 3 substeps of 4 density iterations. Neighbours are found once per step, at
    /// the positions the particles would reach without constraints.
    /// </summary>
    public sealed class FluidBathSample : MonoBehaviour
    {
        [SerializeField]
        Solver solver;

        void Update()
        {
            Keyboard keyboard = Keyboard.current;
            if (keyboard != null && keyboard.rKey.wasPressedThisFrame && solver != null)
            {
                // Re-enabling the solver rebuilds its fluids at their transforms.
                solver.enabled = false;
                solver.enabled = true;
            }
        }

        void OnGUI()
        {
            GUI.Label(new Rect(10f, Screen.height - 30f, 600f, 24f), "R: let the water go again    P: particles / surface");
        }
    }
}
