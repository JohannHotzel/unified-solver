using UnifiedSolver.Rendering;
using UnityEditor;
using UnityEngine;

namespace UnifiedSolver.EditorTools
{
    static class SolverMenuItems
    {
        [MenuItem("GameObject/Unified Solver/Solver", false, 10)]
        static void CreateSolver(MenuCommand command)
        {
            var go = new GameObject("Solver", typeof(Solver), typeof(ParticleRenderer));
            GameObjectUtility.SetParentAndAlign(go, command.context as GameObject);
            Undo.RegisterCreatedObjectUndo(go, "Create Solver");
            Selection.activeObject = go;
        }
    }
}
