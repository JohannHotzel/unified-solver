using System;
using System.Runtime.InteropServices;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>A particle of spray, foam or air in the liquid. Mirrors <c>FoamParticle</c> in Foam.compute.</summary>
    [StructLayout(LayoutKind.Sequential)]
    struct FoamParticle
    {
        /// <summary>In solver space.</summary>
        public Vector3 position;

        /// <summary>Seconds it still lives; dead at 0.</summary>
        public float timeLeft;

        public Vector3 velocity;

        /// <summary>-1 for spray, 0 for foam on the surface, up to 1 for a bubble inside the liquid.</summary>
        public float depth;

        public const int Stride = 32;
    }

    /// <summary>
    /// The pool of spray, foam and bubbles and the kernels that create and move them (Foam.compute), once per step. The
    /// GPU alone fills the pool; the CPU only knows until when a particle may be alive.
    /// </summary>
    sealed class FoamParticleSet : IDisposable
    {
        readonly ComputeShader kernels;
        readonly int spawnKernel;
        readonly int moveKernel;
        double lastDeath = double.NegativeInfinity;
        int seed;

        public FoamParticleSet(int capacity)
        {
            Capacity = capacity;
            kernels = SolverShaders.LoadCompute(SolverShaders.FoamPath);
            spawnKernel = kernels.FindKernel("SpawnFoam");
            moveKernel = kernels.FindKernel("MoveFoam");
            int count = Mathf.Max(capacity, 1);
            Particles = new GraphicsBuffer(GraphicsBuffer.Target.Structured, count, FoamParticle.Stride)
                { name = "UnifiedSolver.FoamParticles" };
            Particles.SetData(new FoamParticle[count]);
            Spawned = new GraphicsBuffer(GraphicsBuffer.Target.Structured, 1, sizeof(uint))
                { name = "UnifiedSolver.FoamSpawned" };
            Spawned.SetData(new uint[1]);
        }

        public int Capacity { get; }

        /// <summary>The ring of particles.</summary>
        public GraphicsBuffer Particles { get; }

        /// <summary>One uint: the particles created so far.</summary>
        public GraphicsBuffer Spawned { get; }

        /// <summary>Whether a particle may still be alive at simulated time <paramref name="time"/>.</summary>
        public bool MayBeAlive(double time) => time < lastDeath;

        /// <summary>
        /// Binds the particles in grid order and the shapes. The surface normals are Akinci's, per sorted index.
        /// </summary>
        public void Bind(CommandBuffer cmd, NeighborGrid grid, GraphicsBuffer sortedStepStart,
            GraphicsBuffer sortedVelocities, GraphicsBuffer surfaceNormals, ColliderSet colliders)
        {
            if (Capacity == 0)
                return;
            foreach (int k in new[] { spawnKernel, moveKernel })
            {
                cmd.SetComputeBufferParam(kernels, k, ShaderIds.FoamParticles, Particles);
                cmd.SetComputeBufferParam(kernels, k, ShaderIds.SortedPositions, grid.SortedPositions);
                cmd.SetComputeBufferParam(kernels, k, ShaderIds.SortedPhases, grid.SortedPhases);
                cmd.SetComputeBufferParam(kernels, k, ShaderIds.SortedVelocities, sortedVelocities);
                cmd.SetComputeBufferParam(kernels, k, ShaderIds.Colliders, colliders.ColliderBuffer);
                cmd.SetComputeBufferParam(kernels, k, ShaderIds.SdfInfos, colliders.SdfInfoBuffer);
                cmd.SetComputeBufferParam(kernels, k, ShaderIds.SdfValues, colliders.SdfValueBuffer);
            }
            cmd.SetComputeBufferParam(kernels, spawnKernel, ShaderIds.FoamSpawned, Spawned);
            cmd.SetComputeBufferParam(kernels, spawnKernel, ShaderIds.Neighbors, grid.Neighbors);
            cmd.SetComputeBufferParam(kernels, spawnKernel, ShaderIds.NeighborCounts, grid.NeighborCounts);
            cmd.SetComputeBufferParam(kernels, spawnKernel, ShaderIds.FluidNormals, surfaceNormals);
            cmd.SetComputeBufferParam(kernels, moveKernel, ShaderIds.SortedStepStart, sortedStepStart);
            cmd.SetComputeBufferParam(kernels, moveKernel, ShaderIds.CellStarts, grid.CellStarts);
        }

        /// <summary>
        /// Moves the living particles over a step that ends at simulated time <paramref name="now"/>, then lets the
        /// <paramref name="activeCount"/> particles of the grid create new ones.
        /// </summary>
        /// <param name="frameFraction">The end of the step within the simulated frame, for the poses of the shapes.</param>
        /// <param name="hasLiquid">Whether any particle is liquid, so there may be new foam.</param>
        public void RecordStep(CommandBuffer cmd, SolverSettings settings, NeighborGrid grid, int activeCount,
            int colliderCount, int stepIndex, int stepCount, bool hasLiquid, double now)
        {
            FoamSettings foam = settings.foam;
            float dt = settings.timeStep;
            bool useGrid = activeCount > 0 && grid.CellSize > 0f;
            cmd.SetComputeIntParam(kernels, ShaderIds.FoamCapacity, Capacity);
            cmd.SetComputeIntParam(kernels, ShaderIds.ActiveCount, activeCount);
            cmd.SetComputeFloatParam(kernels, ShaderIds.KernelRadius, settings.FluidKernelRadius);
            cmd.SetComputeFloatParam(kernels, ShaderIds.ParticleRadius, settings.particleRadius);
            cmd.SetComputeFloatParam(kernels, ShaderIds.StepDt, dt);
            cmd.SetComputeVectorParam(kernels, ShaderIds.Gravity, settings.gravity);

            cmd.SetComputeIntParam(kernels, ShaderIds.FoamUseGrid, useGrid ? 1 : 0);
            cmd.SetComputeIntParam(kernels, ShaderIds.TableSize, grid.TableSize);
            cmd.SetComputeFloatParam(kernels, ShaderIds.InvCellSize, useGrid ? 1f / grid.CellSize : 0f);
            cmd.SetComputeIntParam(kernels, ShaderIds.ColliderCount, colliderCount);
            cmd.SetComputeFloatParam(kernels, ShaderIds.ColliderStepStart, (float)stepIndex / stepCount);
            cmd.SetComputeFloatParam(kernels, ShaderIds.ColliderT1, (stepIndex + 1f) / stepCount);
            cmd.SetComputeIntParam(kernels, ShaderIds.GroundEnabled, settings.groundPlane ? 1 : 0);
            cmd.SetComputeVectorParam(kernels, ShaderIds.GroundPlane, new Vector4(0f, 1f, 0f, 0f));
            // The points are drawn much smaller than the liquid's particles and may come closer to a wall.
            cmd.SetComputeFloatParam(kernels, ShaderIds.DiffuseShapeDistance, 0.25f * settings.particleRadius);
            cmd.SetComputeFloatParam(kernels, ShaderIds.FoamDragBlend, 1f - Mathf.Exp(-foam.drag * dt));
            cmd.SetComputeVectorParam(kernels, ShaderIds.FoamRise, -foam.riseSpeed * settings.gravity.normalized);
            cmd.DispatchCompute(kernels, moveKernel, SolverShaders.GroupCount(Capacity), 1, 1);

            if (!hasLiquid)
                return;
            cmd.SetComputeIntParam(kernels, ShaderIds.FoamSeed, seed++);
            cmd.SetComputeFloatParam(kernels, ShaderIds.FoamAirRate, foam.trappedAir);
            cmd.SetComputeFloatParam(kernels, ShaderIds.FoamCrestRate, foam.waveCrests);
            cmd.SetComputeVectorParam(kernels, ShaderIds.FoamAirSpeed, foam.closingSpeed);
            cmd.SetComputeVectorParam(kernels, ShaderIds.FoamCrestCurvature, foam.crestCurvature);
            cmd.SetComputeVectorParam(kernels, ShaderIds.FoamSpeed, foam.speed);
            cmd.SetComputeVectorParam(kernels, ShaderIds.FoamLifetime, foam.lifetime);
            cmd.DispatchCompute(kernels, spawnKernel, SolverShaders.GroupCount(activeCount), 1, 1);
            lastDeath = Math.Max(lastDeath, now + foam.lifetime.y);
        }

        public void Dispose()
        {
            Particles.Release();
            Spawned.Release();
        }
    }
}
