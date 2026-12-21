using System;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>
    /// Sorted hash grid and per-particle neighbour lists (Neighbors.compute). The domain is unbounded: cells are
    /// hashed into a table whose size depends only on the particle capacity.
    /// </summary>
    sealed class NeighborGrid : IDisposable
    {
        // MAX_NEIGHBORS in SolverCommon.hlsl. A fluid particle lists every particle within its kernel radius 4r plus
        // the collision margin: (4/3) pi (2 + m / 2)^3 particles of a lattice of spacing 2r, 48 at rest density for
        // m = 0.5 and 65 for m = 1, a little more where the fluid is compressed. Contacts alone need far fewer.
        public const int MaxNeighbors = 96;

        static readonly int CellStartsId = Shader.PropertyToID("_CellStarts");
        static readonly int ParticleCellsId = Shader.PropertyToID("_ParticleCells");
        static readonly int ParticleRanksId = Shader.PropertyToID("_ParticleRanks");
        static readonly int SortedSlotsId = Shader.PropertyToID("_SortedSlots");
        static readonly int NeighborsId = Shader.PropertyToID("_Neighbors");
        static readonly int NeighborCountsId = Shader.PropertyToID("_NeighborCounts");
        static readonly int TableSizeId = Shader.PropertyToID("_TableSize");
        static readonly int InvCellSizeId = Shader.PropertyToID("_InvCellSize");
        static readonly int SearchRadiusId = Shader.PropertyToID("_SearchRadius");
        static readonly int FluidSearchRadiusId = Shader.PropertyToID("_FluidSearchRadius");
        static readonly int RestFilterDistanceId = Shader.PropertyToID("_RestFilterDistance");

        readonly ComputeShader shader;
        readonly int clearKernel;
        readonly int hashKernel;
        readonly int scatterKernel;
        readonly int neighborsKernel;
        readonly GpuScan scan;

        public NeighborGrid(int particleCapacity)
        {
            shader = SolverShaders.LoadCompute(SolverShaders.NeighborsPath);
            clearKernel = shader.FindKernel("ClearCells");
            hashKernel = shader.FindKernel("HashParticles");
            scatterKernel = shader.FindKernel("ScatterSorted");
            neighborsKernel = shader.FindKernel("BuildNeighbors");

            // Twice as many buckets as particles keeps buckets short; a power of two allows masking.
            TableSize = Mathf.Max(1024, Mathf.NextPowerOfTwo(2 * particleCapacity));
            scan = new GpuScan(TableSize + 1);

            CellStarts = Create(TableSize + 1, "CellStarts");
            ParticleCells = Create(particleCapacity, "ParticleCells");
            ParticleRanks = Create(particleCapacity, "ParticleRanks");
            SortedSlots = Create(particleCapacity, "SortedSlots");
            Neighbors = Create(particleCapacity * MaxNeighbors, "Neighbors");
            NeighborCounts = Create(particleCapacity, "NeighborCounts");
            NeighborCounts.SetData(new uint[particleCapacity]);
        }

        public int TableSize { get; }

        /// <summary>Edge of the cells of the last build: the 27 cells around a point cover this distance.</summary>
        public float CellSize { get; private set; }

        public GraphicsBuffer CellStarts { get; }
        public GraphicsBuffer ParticleCells { get; }
        public GraphicsBuffer ParticleRanks { get; }
        public GraphicsBuffer SortedSlots { get; }

        /// <summary><see cref="MaxNeighbors"/> slots per particle slot.</summary>
        public GraphicsBuffer Neighbors { get; }

        /// <summary>Neighbours found per particle slot. Values above <see cref="MaxNeighbors"/> mean overflow.</summary>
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
            if (activeCount <= 0)
                return;
            if (!(searchRadius > 0f))
                throw new ArgumentOutOfRangeException(nameof(searchRadius));

            // Cells as large as the largest search radius, so the 27 cells around a particle cover it.
            float cellSize = Mathf.Max(searchRadius, fluidSearchRadius);
            CellSize = cellSize;
            int particleGroups = SolverShaders.GroupCount(activeCount);
            cmd.SetComputeIntParam(shader, TableSizeId, TableSize);
            cmd.SetComputeIntParam(shader, ShaderIds.ActiveCount, activeCount);
            cmd.SetComputeFloatParam(shader, InvCellSizeId, 1f / cellSize);
            cmd.SetComputeFloatParam(shader, SearchRadiusId, searchRadius);
            cmd.SetComputeFloatParam(shader, FluidSearchRadiusId, fluidSearchRadius);
            cmd.SetComputeFloatParam(shader, RestFilterDistanceId, restFilterDistance);

            cmd.SetComputeBufferParam(shader, clearKernel, CellStartsId, CellStarts);
            cmd.DispatchCompute(shader, clearKernel, SolverShaders.GroupCount(TableSize + 1), 1, 1);

            cmd.SetComputeBufferParam(shader, hashKernel, ShaderIds.Positions, positions);
            cmd.SetComputeBufferParam(shader, hashKernel, ShaderIds.ActiveSlots, activeSlots);
            cmd.SetComputeBufferParam(shader, hashKernel, CellStartsId, CellStarts);
            cmd.SetComputeBufferParam(shader, hashKernel, ParticleCellsId, ParticleCells);
            cmd.SetComputeBufferParam(shader, hashKernel, ParticleRanksId, ParticleRanks);
            cmd.DispatchCompute(shader, hashKernel, particleGroups, 1, 1);

            scan.RecordExclusiveScan(cmd, CellStarts, TableSize + 1);

            cmd.SetComputeBufferParam(shader, scatterKernel, ShaderIds.ActiveSlots, activeSlots);
            cmd.SetComputeBufferParam(shader, scatterKernel, CellStartsId, CellStarts);
            cmd.SetComputeBufferParam(shader, scatterKernel, ParticleCellsId, ParticleCells);
            cmd.SetComputeBufferParam(shader, scatterKernel, ParticleRanksId, ParticleRanks);
            cmd.SetComputeBufferParam(shader, scatterKernel, SortedSlotsId, SortedSlots);
            cmd.DispatchCompute(shader, scatterKernel, particleGroups, 1, 1);

            cmd.SetComputeBufferParam(shader, neighborsKernel, ShaderIds.Positions, positions);
            cmd.SetComputeBufferParam(shader, neighborsKernel, ShaderIds.Phases, phases);
            cmd.SetComputeBufferParam(shader, neighborsKernel, ShaderIds.RestPositions, restPositions);
            cmd.SetComputeBufferParam(shader, neighborsKernel, ShaderIds.ActiveSlots, activeSlots);
            cmd.SetComputeBufferParam(shader, neighborsKernel, CellStartsId, CellStarts);
            cmd.SetComputeBufferParam(shader, neighborsKernel, SortedSlotsId, SortedSlots);
            cmd.SetComputeBufferParam(shader, neighborsKernel, NeighborsId, Neighbors);
            cmd.SetComputeBufferParam(shader, neighborsKernel, NeighborCountsId, NeighborCounts);
            cmd.DispatchCompute(shader, neighborsKernel, particleGroups, 1, 1);
        }

        public void Dispose()
        {
            scan.Dispose();
            CellStarts.Release();
            ParticleCells.Release();
            ParticleRanks.Release();
            SortedSlots.Release();
            Neighbors.Release();
            NeighborCounts.Release();
        }

        static GraphicsBuffer Create(int count, string name) =>
            new(GraphicsBuffer.Target.Structured, count, sizeof(uint)) { name = "UnifiedSolver." + name };
    }
}
