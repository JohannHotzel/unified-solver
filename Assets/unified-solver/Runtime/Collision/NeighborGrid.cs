using System;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>
    /// Sorted hash grid and per-particle neighbour lists (Neighbors.compute). The domain is unbounded: cells are
    /// hashed into a table whose size depends only on the particle capacity.
    /// <para>The particles sorted by cell are the grid order; a particle's place in it is its sorted index. The lists
    /// hold sorted indices, and the kernels that walk them read copies of the particle data in grid order
    /// (<see cref="RecordGather"/>), because neighbours are then close together in memory.</para>
    /// </summary>
    sealed class NeighborGrid : IDisposable
    {
        // MAX_NEIGHBORS in SolverCommon.hlsl. A fluid particle lists every particle within its kernel radius 4r plus
        // the collision margin: (4/3) pi (2 + m / 2)^3 particles of a lattice of spacing 2r, 48 at rest density for
        // m = 0.5 and 65 for m = 1, a little more where the fluid is compressed. Contacts alone need far fewer.
        public const int MaxNeighbors = 96;

        static readonly int ParticleCellsId = Shader.PropertyToID("_ParticleCells");
        static readonly int ParticleRanksId = Shader.PropertyToID("_ParticleRanks");
        static readonly int GatherSourceId = Shader.PropertyToID("_GatherSource");
        static readonly int GatherTargetId = Shader.PropertyToID("_GatherTarget");
        static readonly int GatherIntSourceId = Shader.PropertyToID("_GatherIntSource");
        static readonly int GatherIntTargetId = Shader.PropertyToID("_GatherIntTarget");
        static readonly int SearchRadiusId = Shader.PropertyToID("_SearchRadius");
        static readonly int FluidSearchRadiusId = Shader.PropertyToID("_FluidSearchRadius");
        static readonly int RestFilterDistanceId = Shader.PropertyToID("_RestFilterDistance");

        readonly ComputeShader shader;
        readonly int clearKernel;
        readonly int hashKernel;
        readonly int scatterKernel;
        readonly int gatherVectorsKernel;
        readonly int gatherIntsKernel;
        readonly int neighborsKernel;
        readonly GpuScan scan;

        public NeighborGrid(int particleCapacity)
        {
            shader = SolverShaders.LoadCompute(SolverShaders.NeighborsPath);
            clearKernel = shader.FindKernel("ClearCells");
            hashKernel = shader.FindKernel("HashParticles");
            scatterKernel = shader.FindKernel("ScatterSorted");
            gatherVectorsKernel = shader.FindKernel("GatherVectors");
            gatherIntsKernel = shader.FindKernel("GatherInts");
            neighborsKernel = shader.FindKernel("BuildNeighbors");

            // Twice as many buckets as particles keeps buckets short; a power of two allows masking.
            TableSize = Mathf.Max(1024, Mathf.NextPowerOfTwo(2 * particleCapacity));
            scan = new GpuScan(TableSize + 1);

            CellStarts = Create(TableSize + 1, "CellStarts");
            ParticleCells = Create(particleCapacity, "ParticleCells");
            ParticleRanks = Create(particleCapacity, "ParticleRanks");
            SortedSlots = Create(particleCapacity, "SortedSlots");
            SortedPositions = Create(particleCapacity, "SortedPositions", 16);
            SortedPhases = Create(particleCapacity, "SortedPhases");
            Neighbors = Create(SolverShaders.GroupCount(particleCapacity) * SolverShaders.ThreadGroupSize * MaxNeighbors,
                "Neighbors");
            NeighborCounts = Create(particleCapacity, "NeighborCounts", 8);
        }

        public int TableSize { get; }

        /// <summary>Edge of the cells of the last build: the 27 cells around a point cover this distance.</summary>
        public float CellSize { get; private set; }

        /// <summary>Number of particles in the grid order of the last build.</summary>
        public int SortedCount { get; private set; }

        public GraphicsBuffer CellStarts { get; }
        public GraphicsBuffer ParticleCells { get; }
        public GraphicsBuffer ParticleRanks { get; }

        /// <summary>The grid order: the particle slot of every sorted index.</summary>
        public GraphicsBuffer SortedSlots { get; }

        /// <summary>float4 per sorted index: the positions the grid was built for, until gathered again.</summary>
        public GraphicsBuffer SortedPositions { get; }

        /// <summary>Phase per sorted index.</summary>
        public GraphicsBuffer SortedPhases { get; }

        /// <summary><see cref="MaxNeighbors"/> sorted indices per sorted index, solid neighbours before fluid ones,
        /// at the places given by <see cref="NeighborEntry"/>.</summary>
        public GraphicsBuffer Neighbors { get; }

        /// <summary>uint2 per sorted index: all neighbours found (above <see cref="MaxNeighbors"/> the list
        /// overflowed), and how many of the listed ones are solid.</summary>
        public GraphicsBuffer NeighborCounts { get; }

        /// <summary>
        /// Records the grid build and the neighbour lists for the given positions. Pairs closer than
        /// <paramref name="searchRadius"/> that may interact according to their phases become neighbours; pairs with
        /// a fluid particle already within <paramref name="fluidSearchRadius"/> (its kernel radius plus margin).
        /// </summary>
        /// <param name="fluidSearchRadius">0 when there are no fluid particles.</param>
        /// <param name="restPositions">float4 per slot: rest position, w = 1 if set (self-collision filter).</param>
        /// <param name="restFilterDistance">Particles of one group closer than this at rest never collide.</param>
        public void RecordBuild(CommandBuffer cmd, GraphicsBuffer positions, GraphicsBuffer phases,
            GraphicsBuffer restPositions, GraphicsBuffer activeSlots, int activeCount, float searchRadius,
            float fluidSearchRadius, float restFilterDistance)
        {
            SortedCount = Mathf.Max(activeCount, 0);
            if (activeCount <= 0)
                return;
            if (!(searchRadius > 0f))
                throw new ArgumentOutOfRangeException(nameof(searchRadius));

            // Cells as large as the largest search radius, so the 27 cells around a particle cover it.
            float cellSize = Mathf.Max(searchRadius, fluidSearchRadius);
            CellSize = cellSize;
            int particleGroups = SolverShaders.GroupCount(activeCount);
            cmd.SetComputeIntParam(shader, ShaderIds.TableSize, TableSize);
            cmd.SetComputeIntParam(shader, ShaderIds.ActiveCount, activeCount);
            cmd.SetComputeFloatParam(shader, ShaderIds.InvCellSize, 1f / cellSize);
            cmd.SetComputeFloatParam(shader, SearchRadiusId, searchRadius);
            cmd.SetComputeFloatParam(shader, FluidSearchRadiusId, fluidSearchRadius);
            cmd.SetComputeFloatParam(shader, RestFilterDistanceId, restFilterDistance);

            cmd.SetComputeBufferParam(shader, clearKernel, ShaderIds.CellStarts, CellStarts);
            cmd.DispatchCompute(shader, clearKernel, SolverShaders.GroupCount(TableSize + 1), 1, 1);

            cmd.SetComputeBufferParam(shader, hashKernel, ShaderIds.Positions, positions);
            cmd.SetComputeBufferParam(shader, hashKernel, ShaderIds.ActiveSlots, activeSlots);
            cmd.SetComputeBufferParam(shader, hashKernel, ShaderIds.CellStarts, CellStarts);
            cmd.SetComputeBufferParam(shader, hashKernel, ParticleCellsId, ParticleCells);
            cmd.SetComputeBufferParam(shader, hashKernel, ParticleRanksId, ParticleRanks);
            cmd.DispatchCompute(shader, hashKernel, particleGroups, 1, 1);

            scan.RecordExclusiveScan(cmd, CellStarts, TableSize + 1);

            cmd.SetComputeBufferParam(shader, scatterKernel, ShaderIds.ActiveSlots, activeSlots);
            cmd.SetComputeBufferParam(shader, scatterKernel, ShaderIds.CellStarts, CellStarts);
            cmd.SetComputeBufferParam(shader, scatterKernel, ParticleCellsId, ParticleCells);
            cmd.SetComputeBufferParam(shader, scatterKernel, ParticleRanksId, ParticleRanks);
            cmd.SetComputeBufferParam(shader, scatterKernel, ShaderIds.SortedSlots, SortedSlots);
            cmd.DispatchCompute(shader, scatterKernel, particleGroups, 1, 1);

            RecordGather(cmd, positions, SortedPositions);
            cmd.SetComputeBufferParam(shader, gatherIntsKernel, ShaderIds.SortedSlots, SortedSlots);
            cmd.SetComputeBufferParam(shader, gatherIntsKernel, GatherIntSourceId, phases);
            cmd.SetComputeBufferParam(shader, gatherIntsKernel, GatherIntTargetId, SortedPhases);
            cmd.DispatchCompute(shader, gatherIntsKernel, particleGroups, 1, 1);

            cmd.SetComputeBufferParam(shader, neighborsKernel, ShaderIds.SortedPositions, SortedPositions);
            cmd.SetComputeBufferParam(shader, neighborsKernel, ShaderIds.SortedPhases, SortedPhases);
            cmd.SetComputeBufferParam(shader, neighborsKernel, ShaderIds.RestPositions, restPositions);
            cmd.SetComputeBufferParam(shader, neighborsKernel, ShaderIds.CellStarts, CellStarts);
            cmd.SetComputeBufferParam(shader, neighborsKernel, ShaderIds.SortedSlots, SortedSlots);
            cmd.SetComputeBufferParam(shader, neighborsKernel, ShaderIds.Neighbors, Neighbors);
            cmd.SetComputeBufferParam(shader, neighborsKernel, ShaderIds.NeighborCounts, NeighborCounts);
            cmd.DispatchCompute(shader, neighborsKernel, particleGroups, 1, 1);
        }

        /// <summary>
        /// Copies a float4 per particle slot into grid order: target[i] = source[SortedSlots[i]] for every sorted index
        /// of the last build.
        /// </summary>
        public void RecordGather(CommandBuffer cmd, GraphicsBuffer source, GraphicsBuffer target)
        {
            cmd.SetComputeIntParam(shader, ShaderIds.ActiveCount, SortedCount);
            cmd.SetComputeBufferParam(shader, gatherVectorsKernel, ShaderIds.SortedSlots, SortedSlots);
            cmd.SetComputeBufferParam(shader, gatherVectorsKernel, GatherSourceId, source);
            cmd.SetComputeBufferParam(shader, gatherVectorsKernel, GatherTargetId, target);
            cmd.DispatchCompute(shader, gatherVectorsKernel, SolverShaders.GroupCount(SortedCount), 1, 1);
        }

        /// <summary>Place of the k-th neighbour of a sorted index in <see cref="Neighbors"/>, as NeighborEntry in
        /// SolverCommon.hlsl.</summary>
        public static int NeighborEntry(int sortedIndex, int k)
        {
            int lane = sortedIndex % SolverShaders.ThreadGroupSize;
            return (sortedIndex - lane) * MaxNeighbors + k * SolverShaders.ThreadGroupSize + lane;
        }

        public void Dispose()
        {
            scan.Dispose();
            CellStarts.Release();
            ParticleCells.Release();
            ParticleRanks.Release();
            SortedSlots.Release();
            SortedPositions.Release();
            SortedPhases.Release();
            Neighbors.Release();
            NeighborCounts.Release();
        }

        static GraphicsBuffer Create(int count, string name, int stride = sizeof(uint)) =>
            new(GraphicsBuffer.Target.Structured, count, stride) { name = "UnifiedSolver." + name };
    }
}
