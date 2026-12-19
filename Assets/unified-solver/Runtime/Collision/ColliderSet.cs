using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>
    /// The kinematic shapes of a solver on the GPU. Keeps the pose of every shape at the end of the last simulated
    /// frame, keyed by id, so a frame can move each shape from that pose to the new one.
    /// </summary>
    sealed class ColliderSet : IDisposable
    {
        [StructLayout(LayoutKind.Sequential)]
        struct GpuCollider  // GpuCollider in ColliderShapes.hlsl
        {
            public Vector4 startPosition;
            public Quaternion startRotation;
            public Vector4 endPosition;
            public Quaternion endRotation;
            public Vector4 size;
            public Vector4 friction;
        }

        [StructLayout(LayoutKind.Sequential)]
        struct GpuSdfInfo  // SdfInfo in ColliderShapes.hlsl
        {
            public Vector4 boundsMin;
            public Vector3Int resolution;
            public int offset;
        }

        const int ColliderStride = 6 * 16;
        const int SdfInfoStride = 32;

        readonly Dictionary<int, (Vector3 position, Quaternion rotation)> lastPoses = new();
        readonly Dictionary<int, (Vector3 position, Quaternion rotation)> nextLastPoses = new();
        readonly Dictionary<SolverSdf, int> sdfIndices = new();
        readonly List<SolverSdf> sdfs = new();
        readonly HashSet<int> idScratch = new();
        readonly HashSet<SolverSdf> sdfScratch = new();
        SolverColliderShape[] shapes = Array.Empty<SolverColliderShape>();
        GpuCollider[] gpuShapes = Array.Empty<GpuCollider>();
        int count;
        bool sdfsDirty;

        public GraphicsBuffer ColliderBuffer { get; private set; }
        public GraphicsBuffer SdfInfoBuffer { get; private set; }
        public GraphicsBuffer SdfValueBuffer { get; private set; }
        public int Count => count;

        public ColliderSet()
        {
            // Kernels need valid bindings even without shapes or distance fields.
            ColliderBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, 16, ColliderStride)
                { name = "UnifiedSolver.Colliders" };
            SdfInfoBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, 1, SdfInfoStride)
                { name = "UnifiedSolver.SdfInfos" };
            SdfValueBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, 1, sizeof(float))
                { name = "UnifiedSolver.SdfValues" };
        }

        /// <summary>Replaces the shapes. Their poses are the targets of the next simulated frame.</summary>
        public void Set(ReadOnlySpan<SolverColliderShape> source)
        {
            idScratch.Clear();
            foreach (SolverColliderShape s in source)
            {
                s.Validate();
                if (!idScratch.Add(s.id))
                    throw new ArgumentException($"collider id {s.id} is used twice");
            }

            if (shapes.Length < source.Length)
                shapes = new SolverColliderShape[Mathf.NextPowerOfTwo(source.Length)];
            source.CopyTo(shapes);
            count = source.Length;

            // The distance fields in use are uploaded again whenever that set changes, so fields that are no longer
            // used do not stay on the GPU.
            sdfScratch.Clear();
            for (int i = 0; i < count; i++)
            {
                if (shapes[i].type == ColliderShapeType.Sdf)
                    sdfScratch.Add(shapes[i].sdf);
            }

            bool changed = sdfScratch.Count != sdfs.Count;
            foreach (SolverSdf sdf in sdfScratch)
                changed |= !sdfIndices.ContainsKey(sdf);
            if (changed)
            {
                sdfs.Clear();
                sdfs.AddRange(sdfScratch);
                sdfIndices.Clear();
                for (int i = 0; i < sdfs.Count; i++)
                    sdfIndices.Add(sdfs[i], i);
                sdfsDirty = true;
            }
        }

        /// <summary>
        /// Records the upload for a frame: every shape moves from its last pose to the pose given to
        /// <see cref="Set"/>. Shapes seen for the first time start at rest.
        /// </summary>
        public void RecordUpload(CommandBuffer cmd)
        {
            if (sdfsDirty)
                UploadSdfs();

            if (count == 0)
            {
                // Shapes that come back later start at rest instead of sweeping from a pose long ago.
                lastPoses.Clear();
                return;
            }

            if (gpuShapes.Length < count)
                gpuShapes = new GpuCollider[Mathf.NextPowerOfTwo(count)];
            if (ColliderBuffer.count < count)
            {
                ColliderBuffer.Release();
                ColliderBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, Mathf.NextPowerOfTwo(count),
                    ColliderStride) { name = "UnifiedSolver.Colliders" };
            }

            nextLastPoses.Clear();
            for (int i = 0; i < count; i++)
            {
                SolverColliderShape s = shapes[i];
                Quaternion end = Normalize(s.rotation);
                (Vector3 position, Quaternion rotation) start =
                    lastPoses.TryGetValue(s.id, out var last) ? last : (s.position, end);
                // Interpolate along the shorter arc.
                if (Quaternion.Dot(start.rotation, end) < 0f)
                    end = new Quaternion(-end.x, -end.y, -end.z, -end.w);

                int sdfIndex = s.type == ColliderShapeType.Sdf ? sdfIndices[s.sdf] : 0;
                gpuShapes[i] = new GpuCollider
                {
                    startPosition = new Vector4(start.position.x, start.position.y, start.position.z, (float)s.type),
                    startRotation = start.rotation,
                    endPosition = new Vector4(s.position.x, s.position.y, s.position.z, sdfIndex),
                    endRotation = end,
                    size = new Vector4(s.size.x, s.size.y, s.size.z, s.BoundingRadius),
                    friction = new Vector4(s.staticFriction, s.dynamicFriction, 0f, 0f),
                };
                nextLastPoses[s.id] = (s.position, end);
            }

            lastPoses.Clear();
            foreach (var pair in nextLastPoses)
                lastPoses.Add(pair.Key, pair.Value);

            cmd.SetBufferData(ColliderBuffer, gpuShapes, 0, 0, count);
        }

        public void Dispose()
        {
            ColliderBuffer.Release();
            SdfInfoBuffer.Release();
            SdfValueBuffer.Release();
        }

        void UploadSdfs()
        {
            sdfsDirty = false;
            var infos = new GpuSdfInfo[sdfs.Count];
            int total = 0;
            for (int i = 0; i < sdfs.Count; i++)
            {
                SolverSdf sdf = sdfs[i];
                infos[i] = new GpuSdfInfo
                {
                    boundsMin = new Vector4(sdf.BoundsMin.x, sdf.BoundsMin.y, sdf.BoundsMin.z, sdf.CellSize),
                    resolution = sdf.Resolution,
                    offset = total,
                };
                total += sdf.Values.Length;
            }

            var values = new float[Mathf.Max(total, 1)];
            for (int i = 0; i < sdfs.Count; i++)
                sdfs[i].Values.CopyTo(values.AsSpan(infos[i].offset));

            SdfInfoBuffer.Release();
            SdfValueBuffer.Release();
            SdfInfoBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, Mathf.Max(infos.Length, 1),
                SdfInfoStride) { name = "UnifiedSolver.SdfInfos" };
            SdfValueBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, values.Length, sizeof(float))
                { name = "UnifiedSolver.SdfValues" };
            if (infos.Length > 0)
                SdfInfoBuffer.SetData(infos);
            SdfValueBuffer.SetData(values);
        }

        static Quaternion Normalize(Quaternion q)
        {
            float length = Mathf.Sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
            return new Quaternion(q.x / length, q.y / length, q.z / length, q.w / length);
        }
    }
}
