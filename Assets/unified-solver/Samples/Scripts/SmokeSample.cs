using UnityEngine;
using UnityEngine.InputSystem;

namespace UnifiedSolver.Samples
{
    /// <summary>
    /// Phase 8 samples (Flex §7.2): gas simulated as a fluid, drawn by the smoke it carries
    /// (<see cref="Rendering.SmokeRenderer"/>). R starts the scene again; P (a <see cref="FluidViewToggle"/>) shows the
    /// gas particles instead of the smoke.
    /// </summary>
    public sealed class SmokeSample : MonoBehaviour
    {
        [SerializeField]
        Solver solver;

        [SerializeField]
        string hint = "R: start again    P: gas particles / smoke";

        void Update()
        {
            Keyboard keyboard = Keyboard.current;
            if (keyboard != null && keyboard.rKey.wasPressedThisFrame && solver != null)
            {
                // Re-enabling the solver rebuilds everything in it at its transform.
                solver.enabled = false;
                solver.enabled = true;
            }
        }

        void OnGUI()
        {
            GUI.Label(new Rect(10f, Screen.height - 30f, 600f, 24f), hint);
        }
    }
}
