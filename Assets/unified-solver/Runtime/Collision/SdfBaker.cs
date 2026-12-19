using System;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>
    /// Bakes a <see cref="SolverSdf"/> from a triangle mesh on the GPU (SdfBake.compute): exact distances to the
    /// triangles, sign from the generalized winding number. The mesh should be closed; small holes are tolerated.
    /// </summary>
    public static class SdfBaker
    {
        const int TrianglesPerDispatch = 1024;

        /// <param name="mesh">Mesh in its local space. All submeshes are used.</param>
        /// <param name="cellsAlongLongestAxis">Grid cells across the longest side of the mesh bounds.</param>
        /// <param name="paddingCells">Extra cells around the bounds, so particles see the field before contact.</param>
        public static SolverSdf Bake(Mesh mesh, int cellsAlongLongestAxis = 64, int paddingCells = 4)
        {
            if (mesh == null)
                throw new ArgumentNullException(nameof(mesh));
            Vector3[] vertices = mesh.vertices;
            int[] indices = mesh.triangles;
            return Bake(vertices, indices, mesh.bounds, cellsAlongLongestAxis, paddingCells);
        }

        public static SolverSdf Bake(Vector3[] vertices, int[] indices, Bounds bounds, int cellsAlongLongestAxis = 64,
            int paddingCells = 4)
        {
            if (vertices == null || vertices.Length == 0 || indices == null || indices.Length < 3 ||
                indices.Length % 3 != 0)
                throw new ArgumentException("the mesh needs triangles");
            if (cellsAlongLongestAxis < 1 || paddingCells < 0)
                throw new ArgumentOutOfRangeException(nameof(cellsAlongLongestAxis));

            Vector3 extent = bounds.size;
            float longest = Mathf.Max(extent.x, Mathf.Max(extent.y, extent.z));
            if (!(longest > 0f))
                throw new ArgumentException("the mesh has no extent");

            float cellSize = longest / cellsAlongLongestAxis;
            Vector3 boundsMin = bounds.min - paddingCells * cellSize * Vector3.one;
            var resolution = new Vector3Int(
                Mathf.CeilToInt(extent.x / cellSize) + 1 + 2 * paddingCells,
                Mathf.CeilToInt(extent.y / cellSize) + 1 + 2 * paddingCells,
                Mathf.CeilToInt(extent.z / cellSize) + 1 + 2 * paddingCells);
            int sampleCount = resolution.x * resolution.y * resolution.z;
            int triangleCount = indices.Length / 3;

            var vertexData = new Vector4[vertices.Length];
            for (int i = 0; i < vertices.Length; i++)
                vertexData[i] = vertices[i];
            var triangleData = new int[triangleCount * 4];
            for (int t = 0; t < triangleCount; t++)
            {
                triangleData[4 * t] = indices[3 * t];
                triangleData[4 * t + 1] = indices[3 * t + 1];
                triangleData[4 * t + 2] = indices[3 * t + 2];
            }

            ComputeShader shader = SolverShaders.LoadCompute(SolverShaders.SdfBakePath);
            int chunkKernel = shader.FindKernel("BakeChunk");
            int finalizeKernel = shader.FindKernel("Finalize");

            var vertexBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, vertexData.Length, 16);
            var triangleBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, triangleCount, 16);
            var distanceSq = new GraphicsBuffer(GraphicsBuffer.Target.Structured, sampleCount, sizeof(float));
            var winding = new GraphicsBuffer(GraphicsBuffer.Target.Structured, sampleCount, sizeof(float));
            var values = new GraphicsBuffer(GraphicsBuffer.Target.Structured, sampleCount, sizeof(float));
            var cmd = new CommandBuffer { name = "UnifiedSolver.BakeSdf" };
            try
            {
                vertexBuffer.SetData(vertexData);
                triangleBuffer.SetData(triangleData);
                var init = new float[sampleCount];
                winding.SetData(init);
                Array.Fill(init, float.MaxValue);
                distanceSq.SetData(init);

                cmd.SetComputeVectorParam(shader, "_BoundsMin", boundsMin);
                cmd.SetComputeFloatParam(shader, "_CellSize", cellSize);
                cmd.SetComputeIntParams(shader, "_Resolution", resolution.x, resolution.y, resolution.z);
                cmd.SetComputeIntParam(shader, "_SampleCount", sampleCount);
                cmd.SetComputeBufferParam(shader, chunkKernel, "_Vertices", vertexBuffer);
                cmd.SetComputeBufferParam(shader, chunkKernel, "_Triangles", triangleBuffer);
                cmd.SetComputeBufferParam(shader, chunkKernel, "_DistanceSq", distanceSq);
                cmd.SetComputeBufferParam(shader, chunkKernel, "_Winding", winding);
                int groups = (sampleCount + 63) / 64;
                for (int start = 0; start < triangleCount; start += TrianglesPerDispatch)
                {
                    cmd.SetComputeIntParam(shader, "_TriangleStart", start);
                    cmd.SetComputeIntParam(shader, "_TriangleEnd", Mathf.Min(start + TrianglesPerDispatch, triangleCount));
                    cmd.DispatchCompute(shader, chunkKernel, groups, 1, 1);
                }

                cmd.SetComputeBufferParam(shader, finalizeKernel, "_DistanceSq", distanceSq);
                cmd.SetComputeBufferParam(shader, finalizeKernel, "_Winding", winding);
                cmd.SetComputeBufferParam(shader, finalizeKernel, "_Values", values);
                cmd.DispatchCompute(shader, finalizeKernel, groups, 1, 1);
                Graphics.ExecuteCommandBuffer(cmd);

                var result = new float[sampleCount];
                values.GetData(result);
                return SolverSdf.Create(boundsMin, cellSize, resolution, result);
            }
            finally
            {
                cmd.Release();
                values.Release();
                winding.Release();
                distanceSq.Release();
                triangleBuffer.Release();
                vertexBuffer.Release();
            }
        }
    }
}
