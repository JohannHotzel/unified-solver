namespace UnifiedSolver
{
    /// <summary>Per-frame and cumulative statistics of a <see cref="SolverCore"/>.</summary>
    public struct SolverStats
    {
        /// <summary>Steps executed by the last <see cref="SolverCore.Simulate"/> or <see cref="SolverCore.Step"/> call.</summary>
        public int StepsLastFrame;

        /// <summary>Steps executed since the solver was created.</summary>
        public long TotalSteps;

        /// <summary>Steps dropped because more were due than <see cref="SolverSettings.maxStepsPerFrame"/>.</summary>
        public long DroppedSteps;

        /// <summary>Simulated time in seconds.</summary>
        public double SimulatedTime;

        /// <summary>CPU time for recording and submitting the most recent frame that uploaded data or ran steps.</summary>
        public float CpuMilliseconds;

        /// <summary>
        /// GPU time of all solver steps in the previous frame, summed over all solvers.
        /// NaN if the platform has no GPU recorder.
        /// </summary>
        public float GpuMilliseconds;
    }
}
