using Unity.Profiling;
using UnityEngine.Profiling;

namespace UnifiedSolver
{
    /// <summary>
    /// CPU markers and GPU samplers of the solver. The GPU samplers wrap command buffer sections and show up in
    /// the Profiler and the Frame Debugger under the same names.
    /// </summary>
    static class SolverProfiling
    {
        public static readonly ProfilerMarker Simulate = new("UnifiedSolver.Simulate");

        public static readonly CustomSampler Step =
            CustomSampler.Create("UnifiedSolver.Step", collectGpuData: true);

        public static readonly CustomSampler CollisionDetection =
            CustomSampler.Create("UnifiedSolver.CollisionDetection", collectGpuData: true);

        public static readonly CustomSampler Substeps =
            CustomSampler.Create("UnifiedSolver.Substeps", collectGpuData: true);
    }
}
