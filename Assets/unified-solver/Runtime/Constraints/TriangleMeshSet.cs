using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>
    /// Triangle meshes over solver particles (cloth, balloons). The GPU gets all triangles in one buffer plus, per
    /// particle slot, the list of triangles that touch it (compressed rows), so per-particle kernels gather their
    /// triangles without atomics: aerodynamic forces, normals for rendering and the volume gradient. Any change
    /// rebuilds the GPU data on the next upload, which is cheap next to creating the meshes.
    /// </summary>
    sealed class TriangleMeshSet : IDisposable
    {
        [StructLayout(LayoutKind.Sequential)]
        struct GpuMesh
        {
            public Vector4 properties;  // drag, lift, target volume, volume compliance
            public int triangleStart;
            public int triangleCount;
            public int particleStart;
            public int particleCount;
        }

        const int GpuMeshStride = 32;

        sealed class Entry
        {
            public int[] triangles;
            public TriangleMeshProperties properties;
        }

        /// <summary>Location of a mesh with a volume constraint in the GPU buffers.</summary>
        public struct VolumeMesh
        {
            public int index;
            public int triangleStart;
            public int triangleCount;
            public int particleStart;
            public int particleCount;
        }

        readonly int particleCapacity;
        readonly List<Entry> meshes = new();
        readonly Stack<int> freeIds = new();
        readonly List<VolumeMesh> volumeMeshes = new();
        bool topologyDirty;
        bool propertiesDirty;
        int triangleTotal;
        int aerodynamicMeshes;

        GpuMesh[] gpuMeshes = Array.Empty<GpuMesh>();
        int meshCount;

        public TriangleMeshSet(int particleCapacity)
        {
            this.particleCapacity = particleCapacity;
            ParticleTriangles = new GraphicsBuffer(GraphicsBuffer.Target.Structured, particleCapacity, 8)
                { name = "UnifiedSolver.ParticleTriangles" };
            ParticleTriangles.SetData(new Vector2Int[particleCapacity]);
            Normals = new GraphicsBuffer(GraphicsBuffer.Target.Structured, particleCapacity, 16)
                { name = "UnifiedSolver.Normals" };
            Normals.SetData(new Vector4[particleCapacity]);
            AllocateTopologyBuffers(1, 1, 1);
            MeshBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, 1, GpuMeshStride)
                { name = "UnifiedSolver.TriangleMeshes" };
            VolumeStates = new GraphicsBuffer(GraphicsBuffer.Target.Structured, 1, 16)
                { name = "UnifiedSolver.VolumeStates" };
        }

        public int Count => meshes.Count - freeIds.Count;

        public int TriangleCount => triangleTotal;

        public bool HasAerodynamics => aerodynamicMeshes > 0;

        public IReadOnlyList<VolumeMesh> VolumeMeshes => volumeMeshes;

        /// <summary>int4 per triangle: particle slots, mesh index.</summary>
        public GraphicsBuffer Triangles { get; private set; }

        public GraphicsBuffer MeshBuffer { get; private set; }

        /// <summary>uint2 per particle slot: start and count in <see cref="TriangleRefs"/>.</summary>
        public GraphicsBuffer ParticleTriangles { get; }

        public GraphicsBuffer TriangleRefs { get; private set; }

        /// <summary>Particle slots of every mesh, mesh after mesh.</summary>
        public GraphicsBuffer MeshParticles { get; private set; }

        /// <summary>float4 per <see cref="MeshParticles"/> entry: volume gradient, w · |gradient|².</summary>
        public GraphicsBuffer VolumeGradients { get; private set; }

        /// <summary>float4 per mesh: λ, Δλ of the last iteration, volume, Σ w |∇C|².</summary>
        public GraphicsBuffer VolumeStates { get; private set; }

        /// <summary>float4 per particle slot: unit normal averaged over its triangles (area weighted).</summary>
        public GraphicsBuffer Normals { get; }

        public int Add(ReadOnlySpan<int> triangles, TriangleMeshProperties properties)
        {
            if (triangles.Length == 0 || triangles.Length % 3 != 0)
                throw new ArgumentException("a triangle mesh needs three particle slots per triangle", nameof(triangles));
            foreach (int slot in triangles)
            {
                if ((uint)slot >= (uint)particleCapacity)
                    throw new ArgumentOutOfRangeException(nameof(triangles), slot,
                        $"particle slot out of range [0, {particleCapacity})");
            }
            properties.Validate();

            var entry = new Entry { triangles = triangles.ToArray(), properties = properties };
            int id;
            if (freeIds.Count > 0)
            {
                id = freeIds.Pop();
                meshes[id] = entry;
            }
            else
            {
                id = meshes.Count;
                meshes.Add(entry);
            }
            topologyDirty = true;
            return id;
        }

        public void SetProperties(int id, TriangleMeshProperties properties)
        {
            properties.Validate();
            Entry entry = Get(id);
            bool volumeChanged = entry.properties.HasVolume != properties.HasVolume;
            entry.properties = properties;
            if (volumeChanged)
                topologyDirty = true;
            else
                propertiesDirty = true;
        }

        public TriangleMeshProperties GetProperties(int id) => Get(id).properties;

        public void Remove(int id)
        {
            Get(id);
            meshes[id] = null;
            freeIds.Push(id);
            topologyDirty = true;
        }

        /// <summary>Records the upload of changed meshes. Returns true if commands were recorded.</summary>
        public bool RecordUpload(CommandBuffer cmd)
        {
            if (topologyDirty)
            {
                RebuildTopology(cmd);
                topologyDirty = false;
                propertiesDirty = false;
                return true;
            }

            if (propertiesDirty)
            {
                UpdateMeshProperties();
                cmd.SetBufferData(MeshBuffer, gpuMeshes, 0, 0, Math.Max(meshCount, 1));
                propertiesDirty = false;
                return true;
            }

            return false;
        }

        public void Dispose()
        {
            Triangles?.Release();
            MeshBuffer?.Release();
            ParticleTriangles.Release();
            TriangleRefs?.Release();
            MeshParticles?.Release();
            VolumeGradients?.Release();
            VolumeStates?.Release();
            Normals.Release();
        }

        Entry Get(int id)
        {
            if ((uint)id >= (uint)meshes.Count || meshes[id] == null)
                throw new ArgumentOutOfRangeException(nameof(id), id, "triangle mesh does not exist");
            return meshes[id];
        }

        void UpdateMeshProperties()
        {
            aerodynamicMeshes = 0;
            int index = 0;
            foreach (Entry entry in meshes)
            {
                if (entry == null)
                    continue;
                TriangleMeshProperties p = entry.properties;
                gpuMeshes[index].properties = new Vector4(p.drag, p.lift, p.pressure * p.restVolume,
                    p.volumeCompliance);
                if (p.HasAerodynamics)
                    aerodynamicMeshes++;
                index++;
            }
        }

        void RebuildTopology(CommandBuffer cmd)
        {
            meshCount = Count;
            if (gpuMeshes.Length < Math.Max(meshCount, 1))
                gpuMeshes = new GpuMesh[Mathf.NextPowerOfTwo(Math.Max(meshCount, 1))];

            // Triangles mesh after mesh, skipping degenerate ones (welded poles of a UV sphere).
            var triangleData = new List<Vector4Int>();
            var meshParticles = new List<int>();
            var trianglesPerSlot = new int[particleCapacity];
            var seen = new HashSet<int>();
            volumeMeshes.Clear();
            int index = 0;
            foreach (Entry entry in meshes)
            {
                if (entry == null)
                    continue;
                int triangleStart = triangleData.Count;
                int particleStart = meshParticles.Count;
                seen.Clear();
                int[] t = entry.triangles;
                for (int i = 0; i < t.Length; i += 3)
                {
                    int a = t[i], b = t[i + 1], c = t[i + 2];
                    if (a == b || b == c || a == c)
                        continue;
                    triangleData.Add(new Vector4Int(a, b, c, index));
                    trianglesPerSlot[a]++;
                    trianglesPerSlot[b]++;
                    trianglesPerSlot[c]++;
                    if (seen.Add(a)) meshParticles.Add(a);
                    if (seen.Add(b)) meshParticles.Add(b);
                    if (seen.Add(c)) meshParticles.Add(c);
                }

                gpuMeshes[index] = new GpuMesh
                {
                    triangleStart = triangleStart,
                    triangleCount = triangleData.Count - triangleStart,
                    particleStart = particleStart,
                    particleCount = meshParticles.Count - particleStart,
                };
                if (entry.properties.HasVolume)
                {
                    volumeMeshes.Add(new VolumeMesh
                    {
                        index = index,
                        triangleStart = triangleStart,
                        triangleCount = triangleData.Count - triangleStart,
                        particleStart = particleStart,
                        particleCount = meshParticles.Count - particleStart,
                    });
                }
                index++;
            }
            UpdateMeshProperties();
            triangleTotal = triangleData.Count;

            // Compressed rows: per slot (start, count) into the triangle references.
            var rows = new Vector2Int[particleCapacity];
            int offset = 0;
            for (int slot = 0; slot < particleCapacity; slot++)
            {
                rows[slot] = new Vector2Int(offset, trianglesPerSlot[slot]);
                offset += trianglesPerSlot[slot];
            }
            var refs = new int[Math.Max(offset, 1)];
            var fill = new int[particleCapacity];
            for (int i = 0; i < triangleData.Count; i++)
            {
                Vector4Int tri = triangleData[i];
                refs[rows[tri.x].x + fill[tri.x]++] = i;
                refs[rows[tri.y].x + fill[tri.y]++] = i;
                refs[rows[tri.z].x + fill[tri.z]++] = i;
            }

            AllocateTopologyBuffers(Math.Max(triangleData.Count, 1), refs.Length, Math.Max(meshParticles.Count, 1));
            if (MeshBuffer.count < gpuMeshes.Length)
            {
                MeshBuffer.Release();
                VolumeStates.Release();
                MeshBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, gpuMeshes.Length, GpuMeshStride)
                    { name = "UnifiedSolver.TriangleMeshes" };
                VolumeStates = new GraphicsBuffer(GraphicsBuffer.Target.Structured, gpuMeshes.Length, 16)
                    { name = "UnifiedSolver.VolumeStates" };
            }

            if (triangleData.Count > 0)
                cmd.SetBufferData(Triangles, triangleData);
            cmd.SetBufferData(TriangleRefs, refs);
            cmd.SetBufferData(ParticleTriangles, rows);
            if (meshParticles.Count > 0)
                cmd.SetBufferData(MeshParticles, meshParticles);
            cmd.SetBufferData(MeshBuffer, gpuMeshes, 0, 0, Math.Max(meshCount, 1));
            cmd.SetBufferData(VolumeStates, new Vector4[VolumeStates.count]);
        }

        void AllocateTopologyBuffers(int triangles, int refs, int meshParticles)
        {
            if (Triangles == null || Triangles.count < triangles)
            {
                Triangles?.Release();
                Triangles = new GraphicsBuffer(GraphicsBuffer.Target.Structured, Mathf.NextPowerOfTwo(triangles), 16)
                    { name = "UnifiedSolver.Triangles" };
            }
            if (TriangleRefs == null || TriangleRefs.count < refs)
            {
                TriangleRefs?.Release();
                TriangleRefs = new GraphicsBuffer(GraphicsBuffer.Target.Structured, Mathf.NextPowerOfTwo(refs),
                    sizeof(int)) { name = "UnifiedSolver.TriangleRefs" };
            }
            if (MeshParticles == null || MeshParticles.count < meshParticles)
            {
                MeshParticles?.Release();
                VolumeGradients?.Release();
                int capacity = Mathf.NextPowerOfTwo(meshParticles);
                MeshParticles = new GraphicsBuffer(GraphicsBuffer.Target.Structured, capacity, sizeof(int))
                    { name = "UnifiedSolver.MeshParticles" };
                VolumeGradients = new GraphicsBuffer(GraphicsBuffer.Target.Structured, capacity, 16)
                    { name = "UnifiedSolver.VolumeGradients" };
            }
        }

        [StructLayout(LayoutKind.Sequential)]
        struct Vector4Int
        {
            public int x, y, z, w;

            public Vector4Int(int x, int y, int z, int w)
            {
                this.x = x;
                this.y = y;
                this.z = z;
                this.w = w;
            }
        }
    }
}
