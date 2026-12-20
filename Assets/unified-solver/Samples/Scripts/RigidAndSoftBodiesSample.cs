using UnityEngine;
using UnityEngine.InputSystem;

namespace UnifiedSolver.Samples
{
    /// <summary>
    /// Phase 5 sample: rigid, soft and plastic bodies through shape matching (Flex §5), built from
    /// <see cref="SolverBody"/> components in the scene.
    /// - A tower of eight boxes.
    /// - 36 rings with random orientations falling into a bin, Flex Fig. 9 in small; their particles carry a
    ///   sampled distance field (Flex §5.1).
    /// - Three bunnies dropped onto the floor: rigid, soft (compliance) and plastic (keeps its dent).
    /// Rigid and soft bodies live in two solvers: piles of rigid bodies need several iterations per substep to stay
    /// stiff, while iterations make soft bodies stiffer than their compliance (see the roadmap). R rebuilds
    /// everything.
    /// </summary>
    public sealed class RigidAndSoftBodiesSample : MonoBehaviour
    {
        [SerializeField]
        Solver[] solvers;

        void Update()
        {
            Keyboard keyboard = Keyboard.current;
            if (keyboard != null && keyboard.rKey.wasPressedThisFrame)
                Rebuild();
        }

        /// <summary>Recreates the solvers; their body components rebuild at their transforms.</summary>
        public void Rebuild()
        {
            foreach (Solver solver in solvers)
            {
                if (solver == null)
                    continue;
                solver.enabled = false;
                solver.enabled = true;
            }
        }
    }
}
