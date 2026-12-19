using System;
using System.Diagnostics;
using UnityEngine;
using UnityEngine.Profiling;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>
    /// The engine behind a <see cref="Solver"/> component. It owns the GPU resources and records one command
    /// buffer per frame. It needs no GameObject, so tests and tools can drive it directly.
    /// </summary>
    public sealed class SolverCore : IDisposable
    {
        readonly SolverSettings settings;
        readonly FixedStepClock clock;
        readonly CommandBuffer commands;
        readonly Recorder gpuRecorder;
        readonly Stopwatch stopwatch = new();
        SolverStats stats;
        bool disposed;

        public SolverCore(SolverSettings settings)
        {
            this.settings = settings ?? throw new ArgumentNullException(nameof(settings));
            settings.Validate();

            clock = new FixedStepClock(settings.timeStep, settings.maxStepsPerFrame);
            commands = new CommandBuffer { name = "UnifiedSolver" };

            if (SystemInfo.supportsGpuRecorder)
            {
                gpuRecorder = SolverProfiling.Step.GetRecorder();
                gpuRecorder.enabled = true;
            }

            stats.GpuMilliseconds = float.NaN;
        }

        /// <summary>Settings read at the start of every step. Changes take effect on the next step.</summary>
        public SolverSettings Settings => settings;

        public SolverStats Stats => stats;

        /// <summary>Fraction of a step not yet simulated, in [0, 1). Useful for render interpolation.</summary>
        public float InterpolationAlpha => clock.Alpha;

        public bool IsDisposed => disposed;

        /// <summary>
        /// Advances the clock by <paramref name="deltaTime"/> and runs all steps that are due, up to
        /// <see cref="SolverSettings.maxStepsPerFrame"/>. Returns the number of steps executed.
        /// </summary>
        public int Simulate(float deltaTime)
        {
            ThrowIfDisposed();
            using (SolverProfiling.Simulate.Auto())
            {
                settings.Validate();
                clock.StepSize = settings.timeStep;
                clock.MaxStepsPerFrame = settings.maxStepsPerFrame;

                int steps = clock.Advance(deltaTime);
                Execute(steps);
                return steps;
            }
        }

        /// <summary>Runs exactly one step, independent of the clock. Used for single-stepping and tests.</summary>
        public void Step()
        {
            ThrowIfDisposed();
            using (SolverProfiling.Simulate.Auto())
            {
                settings.Validate();
                Execute(1);
            }
        }

        public void Dispose()
        {
            if (disposed)
                return;
            disposed = true;
            commands.Release();
        }

        void Execute(int steps)
        {
            stopwatch.Restart();
            if (steps > 0)
            {
                commands.Clear();
                for (int i = 0; i < steps; i++)
                    RecordStep(commands);
                Graphics.ExecuteCommandBuffer(commands);
            }
            stopwatch.Stop();

            stats.StepsLastFrame = steps;
            stats.TotalSteps += steps;
            stats.SimulatedTime += steps * (double)settings.timeStep;
            stats.DroppedSteps = clock.DroppedSteps;
            stats.CpuMilliseconds = (float)stopwatch.Elapsed.TotalMilliseconds;
            stats.GpuMilliseconds = gpuRecorder is { isValid: true }
                ? gpuRecorder.gpuElapsedNanoseconds * 1e-6f
                : float.NaN;
        }

        // One step follows Flex Alg. 1 combined with Small Steps Alg. 1:
        //   collision detection once (neighbour lists and contacts with a margin, reused by all substeps),
        //   then per substep: predict → iterations × constraint groups (Jacobi, averaged, SOR) → update velocities.
        // Phase 0 records only the profiling scopes; the kernels are added from phase 1 on.
        void RecordStep(CommandBuffer cmd)
        {
            cmd.BeginSample(SolverProfiling.Step);

            cmd.BeginSample(SolverProfiling.CollisionDetection);
            cmd.EndSample(SolverProfiling.CollisionDetection);

            cmd.BeginSample(SolverProfiling.Substeps);
            cmd.EndSample(SolverProfiling.Substeps);

            cmd.EndSample(SolverProfiling.Step);
        }

        void ThrowIfDisposed()
        {
            if (disposed)
                throw new ObjectDisposedException(nameof(SolverCore));
        }
    }
}
