using UnityEngine;
using UnityEngine.InputSystem;

namespace UnifiedSolver.Samples
{
    /// <summary>
    /// Phase 4 sample: cloth and ropes (Flex §8), built from <see cref="SolverCloth"/> and <see cref="SolverRope"/>
    /// components in the scene.
    /// - A flag on a pole in the wind (aerodynamic drag and lift per triangle).
    /// - A sheet draped over the bunny (SDF collider), with self-collision.
    /// - An inflated balloon (volume constraint with pressure).
    /// - Two ropes with 2 kg weights released horizontally from a beam: one breaks at 45 N (the pendulum's tension
    ///   reaches 3 m g = 59 N at the bottom), the other holds.
    /// Cloth and ropes live in two solvers: the cloth solver damps slowly so the sheet comes to rest, the rope
    /// solver does not damp so the pendulums keep swinging. Only the flag has air drag, so the wind moves nothing
    /// else. W toggles the wind, R rebuilds everything.
    /// </summary>
    public sealed class ClothAndRopesSample : MonoBehaviour
    {
        [SerializeField]
        Solver clothSolver;

        [SerializeField]
        Solver ropeSolver;

        [Tooltip("Wind velocity in m/s while the wind is on.")]
        [SerializeField]
        Vector3 wind = new(8f, 0f, 0f);

        [SerializeField]
        bool windOn = true;

        void OnEnable() => ApplyWind();

        void Update()
        {
            Keyboard keyboard = Keyboard.current;
            if (keyboard == null)
                return;

            if (keyboard.wKey.wasPressedThisFrame)
            {
                windOn = !windOn;
                ApplyWind();
            }
            if (keyboard.rKey.wasPressedThisFrame)
                Rebuild();
        }

        /// <summary>Recreates both solvers; their cloth and rope components rebuild in their rest shapes.</summary>
        public void Rebuild()
        {
            foreach (Solver solver in new[] { clothSolver, ropeSolver })
            {
                if (solver == null)
                    continue;
                solver.enabled = false;
                solver.enabled = true;
            }
        }

        public bool WindOn
        {
            get => windOn;
            set
            {
                windOn = value;
                ApplyWind();
            }
        }

        void ApplyWind()
        {
            if (clothSolver != null)
                clothSolver.Settings.wind = windOn ? wind : Vector3.zero;
        }

        void OnGUI()
        {
            GUI.Label(new Rect(10f, Screen.height - 30f, 600f, 24f),
                $"W: wind {(windOn ? "on" : "off")}    R: rebuild");
        }
    }
}
