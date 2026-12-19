using System;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver.Rendering
{
    /// <summary>How a cloth or rope is drawn.</summary>
    [Serializable]
    public struct SolverMeshStyle
    {
        public Color color;

        [Tooltip("Optional texture, mapped with the mesh UVs.")]
        public Texture texture;

        [Range(0f, 1f)]
        public float specular;

        public ShadowCastingMode shadowCasting;

        public bool receiveShadows;

        public static SolverMeshStyle Default => new()
        {
            color = Color.white,
            specular = 0.1f,
            shadowCasting = ShadowCastingMode.On,
            receiveShadows = true,
        };
    }

    /// <summary>
    /// Render mesh of a cloth or rope whose vertices are built on the GPU from the solver buffers every frame
    /// (SolverMeshes.compute) and drawn with an index buffer and the UnifiedSolver/SolverMesh shader. Nothing is read
    /// back to the CPU.
    /// </summary>
    sealed class SolverMeshDrawer : IDisposable
    {
        static ComputeShader kernels;
        static int gatherClothKernel;
        static int buildRopeTubeKernel;

        readonly Material material;
        readonly MaterialPropertyBlock properties = new();
        readonly MaterialPropertyBlock weightProperties = new();
        GraphicsBuffer vertexSlots;
        GraphicsBuffer ropeNeighbors;
        GraphicsBuffer sphereOffsets;
        GraphicsBuffer vertices;
        GraphicsBuffer uvs;
        GraphicsBuffer indices;
        int indexCapacity;

        public SolverMeshDrawer(string name, CullMode cull)
        {
            if (kernels == null)
            {
                kernels = SolverShaders.LoadCompute(SolverShaders.SolverMeshesPath);
                gatherClothKernel = kernels.FindKernel("GatherCloth");
                buildRopeTubeKernel = kernels.FindKernel("BuildRopeTube");
            }

            material = new Material(SolverShaders.LoadShader(SolverShaders.SolverMeshShaderPath))
            {
                name = name,
                hideFlags = HideFlags.HideAndDontSave,
            };
            material.SetFloat(ShaderIds.Cull, (float)cull);
        }

        /// <summary>Render vertices written by the compute kernels.</summary>
        public int VertexCount { get; private set; }

        /// <summary>Indices of the triangles drawn.</summary>
        public int IndexCount { get; private set; }

        /// <summary>
        /// Cloth: one render vertex per entry of <paramref name="slots"/> (the particle it follows) with its UV, and
        /// the triangle list over the render vertices.
        /// </summary>
        public void SetCloth(int[] slots, Vector2[] meshUVs, int[] triangles)
        {
            if (meshUVs == null || meshUVs.Length != slots.Length)
                meshUVs = new Vector2[slots.Length];
            AllocateVertices(slots.Length);
            vertexSlots = Replace(vertexSlots, GraphicsBuffer.Target.Structured, slots.Length, sizeof(int));
            vertexSlots.SetData(slots);
            uvs.SetData(meshUVs);
            SetIndices(triangles, triangles.Length);
        }

        /// <summary>
        /// Rope: rings of <paramref name="sides"/> vertices, <paramref name="subdivisions"/> per link along a spline
        /// through the particles in <paramref name="slots"/> (ring r * subdivisions lies at particle r), followed by
        /// a sphere around the last particle if <paramref name="sphere"/> is given (unit positions, which are also
        /// the normals). The indices are set separately because they change when links break.
        /// </summary>
        public void SetRope(int[] slots, int sides, int subdivisions, Vector3[] sphere)
        {
            int rings = (slots.Length - 1) * subdivisions + 1;
            int ringVertices = rings * sides;
            int sphereCount = sphere?.Length ?? 0;
            AllocateVertices(ringVertices + sphereCount);
            vertexSlots = Replace(vertexSlots, GraphicsBuffer.Target.Structured, slots.Length, sizeof(int));
            vertexSlots.SetData(slots);
            ropeNeighbors = Replace(ropeNeighbors, GraphicsBuffer.Target.Structured, slots.Length, 2 * sizeof(int));
            sphereOffsets = Replace(sphereOffsets, GraphicsBuffer.Target.Structured, Mathf.Max(sphereCount, 1),
                3 * sizeof(float));
            if (sphereCount > 0)
                sphereOffsets.SetData(sphere);

            // Around the tube u follows the angle and v the position in links; a sphere maps its normal's xz.
            var uv = new Vector2[VertexCount];
            for (int r = 0; r < rings; r++)
            {
                for (int k = 0; k < sides; k++)
                    uv[r * sides + k] = new Vector2((float)k / sides, (float)r / subdivisions);
            }
            for (int s = 0; s < sphereCount; s++)
                uv[ringVertices + s] = new Vector2(sphere[s].x, sphere[s].z) * 0.5f + new Vector2(0.5f, 0.5f);
            uvs.SetData(uv);
        }

        /// <summary>Previous and next particle of every rope particle along intact links (itself at an end).</summary>
        public void SetRopeNeighbors(Vector2Int[] neighbors) => ropeNeighbors.SetData(neighbors);

        public void SetIndices(int[] source, int count)
        {
            if (indices == null || indexCapacity < count)
            {
                indexCapacity = Mathf.Max(count, 3);
                indices = Replace(indices, GraphicsBuffer.Target.Index, indexCapacity, sizeof(int));
            }
            indices.SetData(source, 0, 0, count);
            IndexCount = count;
        }

        /// <summary>Writes the cloth vertices from the current particle positions and normals.</summary>
        public void UpdateCloth(SolverCore core)
        {
            int k = gatherClothKernel;
            kernels.SetBuffer(k, ShaderIds.Positions, core.PositionBuffer);
            kernels.SetBuffer(k, ShaderIds.Normals, core.NormalBuffer);
            kernels.SetBuffer(k, ShaderIds.VertexSlots, vertexSlots);
            kernels.SetBuffer(k, ShaderIds.MeshVertices, vertices);
            kernels.SetInt(ShaderIds.VertexCount, VertexCount);
            kernels.Dispatch(k, SolverShaders.GroupCount(VertexCount), 1, 1);
        }

        /// <summary>Writes the rope tube and the weight sphere from the current particle positions.</summary>
        public void UpdateRope(SolverCore core, int particles, int sides, int subdivisions, float radius,
            int sphereVertices, float sphereRadius)
        {
            int k = buildRopeTubeKernel;
            kernels.SetBuffer(k, ShaderIds.Positions, core.PositionBuffer);
            kernels.SetBuffer(k, ShaderIds.VertexSlots, vertexSlots);
            kernels.SetBuffer(k, ShaderIds.RopeNeighbors, ropeNeighbors);
            kernels.SetBuffer(k, ShaderIds.SphereOffsets, sphereOffsets);
            kernels.SetBuffer(k, ShaderIds.MeshVertices, vertices);
            kernels.SetInt(ShaderIds.RopeParticles, particles);
            kernels.SetInt(ShaderIds.RopeSides, sides);
            kernels.SetInt(ShaderIds.RopeSubdivisions, subdivisions);
            kernels.SetFloat(ShaderIds.RopeRadius, radius);
            kernels.SetInt(ShaderIds.SphereVertexCount, sphereVertices);
            kernels.SetFloat(ShaderIds.WeightRadius, sphereRadius);
            kernels.Dispatch(k, 1, 1, 1);
        }

        /// <summary>
        /// Draws the indices [start, start + count). A second call with another colour draws another part of the
        /// same vertices, for example the weight at the end of a rope.
        /// </summary>
        public void Draw(Transform solver, SolverMeshStyle style, Bounds worldBounds, int layer, int start, int count,
            Color? colorOverride = null)
        {
            if (count <= 0)
                return;

            material.SetColor(ShaderIds.BaseColor, style.color);
            material.SetTexture(ShaderIds.BaseMap, style.texture != null ? style.texture : Texture2D.whiteTexture);
            material.SetFloat(ShaderIds.Specular, style.specular);

            MaterialPropertyBlock block = colorOverride.HasValue ? weightProperties : properties;
            block.SetBuffer(ShaderIds.MeshVertices, vertices);
            block.SetBuffer(ShaderIds.MeshUVs, uvs);
            block.SetMatrix(ShaderIds.SolverToWorld, solver.localToWorldMatrix);
            block.SetMatrix(ShaderIds.WorldToSolver, solver.worldToLocalMatrix);
            if (colorOverride.HasValue)
                block.SetColor(ShaderIds.BaseColor, colorOverride.Value);

            var renderParams = new RenderParams(material)
            {
                worldBounds = worldBounds,
                matProps = block,
                shadowCastingMode = style.shadowCasting,
                receiveShadows = style.receiveShadows,
                layer = layer,
            };
            Graphics.RenderPrimitivesIndexed(renderParams, MeshTopology.Triangles, indices, count, start);
        }

        public void Dispose()
        {
            vertexSlots?.Release();
            ropeNeighbors?.Release();
            sphereOffsets?.Release();
            vertices?.Release();
            uvs?.Release();
            indices?.Release();
            vertexSlots = ropeNeighbors = sphereOffsets = vertices = uvs = indices = null;
            RenderingUtility.DestroyRuntimeObject(material);
        }

        void AllocateVertices(int count)
        {
            VertexCount = count;
            vertices = Replace(vertices, GraphicsBuffer.Target.Structured, Mathf.Max(count, 1), 6 * sizeof(float));
            uvs = Replace(uvs, GraphicsBuffer.Target.Structured, Mathf.Max(count, 1), 2 * sizeof(float));
        }

        static GraphicsBuffer Replace(GraphicsBuffer old, GraphicsBuffer.Target target, int count, int stride)
        {
            old?.Release();
            return new GraphicsBuffer(target, count, stride) { name = "UnifiedSolver.SolverMesh" };
        }
    }

    static class RenderingUtility
    {
        /// <summary>Axis-aligned bounds of <paramref name="local"/> after transforming it by an affine matrix.</summary>
        public static Bounds TransformBounds(Matrix4x4 matrix, Bounds local)
        {
            Vector3 center = matrix.MultiplyPoint3x4(local.center);
            Vector3 e = local.extents;
            var extents = new Vector3(
                Mathf.Abs(matrix.m00) * e.x + Mathf.Abs(matrix.m01) * e.y + Mathf.Abs(matrix.m02) * e.z,
                Mathf.Abs(matrix.m10) * e.x + Mathf.Abs(matrix.m11) * e.y + Mathf.Abs(matrix.m12) * e.z,
                Mathf.Abs(matrix.m20) * e.x + Mathf.Abs(matrix.m21) * e.y + Mathf.Abs(matrix.m22) * e.z);
            return new Bounds(center, extents * 2f);
        }

        public static void DestroyRuntimeObject(UnityEngine.Object obj)
        {
            if (obj == null)
                return;
            if (Application.isPlaying)
                UnityEngine.Object.Destroy(obj);
            else
                UnityEngine.Object.DestroyImmediate(obj);
        }
    }
}
