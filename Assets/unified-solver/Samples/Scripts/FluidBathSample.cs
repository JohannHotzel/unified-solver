using UnityEngine;
using UnityEngine.InputSystem;

namespace UnifiedSolver.Samples
{
    /// <summary>
    /// Phase 7 sample after PBF Fig. 1, "Bunny taking a bath": two dam breaks in a bathtub around the Stanford bunny,
    /// clear water from one end and dyed water from the other, drawn as a fluid surface
    /// (<see cref="Rendering.FluidSurfaceRenderer"/>) with a colour per fluid. P (a <see cref="FluidViewToggle"/>)
    /// shows the particles instead, R lets the water go again.
    /// The solver runs the Position Based Fluids configuration of the tests, 240 steps per second, here with 4
    /// iterations: neighbours are found once per step, so substeps would let particles approach unlisted neighbours.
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
