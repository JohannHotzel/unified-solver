using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>
    /// Records an in-place exclusive prefix sum over a uint buffer (Scan.compute). Block totals are scanned
    /// recursively, so any count up to the capacity given at construction works.
    /// </summary>
    sealed class GpuScan : IDisposable
    {
        public const int BlockSize = 512;  // SCAN_BLOCK in Scan.compute

        static readonly int ScanData = Shader.PropertyToID("_ScanData");
        static readonly int BlockSums = Shader.PropertyToID("_BlockSums");
        static readonly int BlockOffsets = Shader.PropertyToID("_BlockOffsets");
        static readonly int ScanCount = Shader.PropertyToID("_ScanCount");

        readonly ComputeShader shader;
        readonly int scanKernel;
        readonly int addKernel;
        readonly List<GraphicsBuffer> levelSums = new();
        readonly int capacity;

        public GpuScan(int capacity)
        {
            if (capacity < 1)
                throw new ArgumentOutOfRangeException(nameof(capacity));
            this.capacity = capacity;

            shader = SolverShaders.LoadCompute(SolverShaders.ScanPath);
            scanKernel = shader.FindKernel("ScanBlocks");
            addKernel = shader.FindKernel("AddBlockOffsets");

            // One buffer of block totals per recursion level, down to a single block.
            int count = capacity;
            do
            {
                count = BlockCount(count);
                levelSums.Add(new GraphicsBuffer(GraphicsBuffer.Target.Structured, count, sizeof(uint))
                    { name = $"UnifiedSolver.ScanLevel{levelSums.Count}" });
            } while (count > 1);
        }

        public void RecordExclusiveScan(CommandBuffer cmd, GraphicsBuffer data, int count)
        {
            if (count > capacity)
                throw new ArgumentOutOfRangeException(nameof(count), count, $"scan capacity is {capacity}");
            if (count > 0)
                RecordLevel(cmd, data, count, 0);
        }

        public void Dispose()
        {
            foreach (GraphicsBuffer buffer in levelSums)
                buffer.Release();
            levelSums.Clear();
        }

        void RecordLevel(CommandBuffer cmd, GraphicsBuffer data, int count, int level)
        {
            int blocks = BlockCount(count);
            GraphicsBuffer sums = levelSums[level];

            cmd.SetComputeIntParam(shader, ScanCount, count);
            cmd.SetComputeBufferParam(shader, scanKernel, ScanData, data);
            cmd.SetComputeBufferParam(shader, scanKernel, BlockSums, sums);
            cmd.DispatchCompute(shader, scanKernel, blocks, 1, 1);

            if (blocks == 1)
                return;

            RecordLevel(cmd, sums, blocks, level + 1);

            cmd.SetComputeIntParam(shader, ScanCount, count);
            cmd.SetComputeBufferParam(shader, addKernel, ScanData, data);
            cmd.SetComputeBufferParam(shader, addKernel, BlockOffsets, sums);
            cmd.DispatchCompute(shader, addKernel, blocks, 1, 1);
        }

        static int BlockCount(int count) => (count + BlockSize - 1) / BlockSize;
    }
}
