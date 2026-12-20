using System;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver.Rendering
{
    /// <summary>
    /// Draws many bodies that share one mesh in a single instanced call with the UnifiedSolver/SolverMesh shader
    /// (SOLVER_BODY): the mesh is uploaded once in rest space, and each instance reads its body's transform from the
    /// solver's body states on the GPU. Nothing is read back to the CPU.
    /// </summary>
    sealed class SolverBodyDrawer : IDisposable
    {
        const string BodyKeyword = "SOLVER_BODY";

        readonly Material material;
        readonly MaterialPropertyBlock properties = new();
        GraphicsBuffer vertices;
        GraphicsBuffer uvs;
        GraphicsBuffer indices;
        GraphicsBuffer bodyIndices;
        int indexCount;
        int instanceCount;

        /// <param name="scale">Uniform scale from the mesh's space to the bodies' rest space.</param>
        public SolverBodyDrawer(string name, Mesh mesh, float scale)
        {
            if (mesh == null)
                throw new ArgumentNullException(nameof(mesh));
            if (!mesh.isReadable)
                throw new ArgumentException($"mesh '{mesh.name}' needs Read/Write enabled", nameof(mesh));

            material = new Material(SolverShaders.LoadShader(SolverShaders.SolverMeshShaderPath))
            {
                name = name,
                hideFlags = HideFlags.HideAndDontSave,
            };
            material.SetFloat(ShaderIds.Cull, (float)CullMode.Back);
            material.EnableKeyword(BodyKeyword);

            Vector3[] positions = mesh.vertices;
            Vector3[] normals = mesh.normals;
            if (normals.Length != positions.Length)
            {
                Mesh copy = UnityEngine.Object.Instantiate(mesh);
                copy.RecalculateNormals();
                normals = copy.normals;
                RenderingUtility.DestroyRuntimeObject(copy);
            }
            Vector2[] meshUVs = mesh.uv;
            if (meshUVs.Length != positions.Length)
                meshUVs = new Vector2[positions.Length];

            var vertexData = new float[positions.Length * 6];
            for (int i = 0; i < positions.Length; i++)
            {
                Vector3 p = positions[i] * scale;
                vertexData[6 * i + 0] = p.x;
                vertexData[6 * i + 1] = p.y;
                vertexData[6 * i + 2] = p.z;
                vertexData[6 * i + 3] = normals[i].x;
                vertexData[6 * i + 4] = normals[i].y;
                vertexData[6 * i + 5] = normals[i].z;
            }
            int[] triangles = mesh.triangles;
            indexCount = triangles.Length;

            vertices = new GraphicsBuffer(GraphicsBuffer.Target.Structured, Mathf.Max(positions.Length, 1),
                6 * sizeof(float)) { name = "UnifiedSolver.BodyMesh" };
            vertices.SetData(vertexData);
            uvs = new GraphicsBuffer(GraphicsBuffer.Target.Structured, Mathf.Max(positions.Length, 1),
                2 * sizeof(float)) { name = "UnifiedSolver.BodyMeshUVs" };
            uvs.SetData(meshUVs);
            indices = new GraphicsBuffer(GraphicsBuffer.Target.Index, Mathf.Max(indexCount, 3), sizeof(int))
                { name = "UnifiedSolver.BodyMeshIndices" };
            indices.SetData(triangles);
        }

        /// <summary>The body ids to draw, one instance each.</summary>
        public void SetBodies(int[] ids)
        {
            instanceCount = ids.Length;
            if (bodyIndices == null || bodyIndices.count < Mathf.Max(ids.Length, 1))
            {
                bodyIndices?.Release();
                bodyIndices = new GraphicsBuffer(GraphicsBuffer.Target.Structured, Mathf.Max(ids.Length, 1),
                    sizeof(uint)) { name = "UnifiedSolver.BodyIndices" };
            }
            if (ids.Length > 0)
                bodyIndices.SetData(ids);
        }

        public void Draw(SolverCore core, Transform solver, SolverMeshStyle style, Bounds worldBounds, int layer)
        {
            if (instanceCount == 0 || indexCount == 0)
                return;

            material.SetColor(ShaderIds.BaseColor, style.color);
            material.SetTexture(ShaderIds.BaseMap, style.texture != null ? style.texture : Texture2D.whiteTexture);
            material.SetFloat(ShaderIds.Specular, style.specular);

            properties.SetBuffer(ShaderIds.MeshVertices, vertices);
            properties.SetBuffer(ShaderIds.MeshUVs, uvs);
            properties.SetBuffer(ShaderIds.BodyStates, core.BodyStateBuffer);
            properties.SetBuffer(ShaderIds.BodyIndices, bodyIndices);
            properties.SetMatrix(ShaderIds.SolverToWorld, solver.localToWorldMatrix);
            properties.SetMatrix(ShaderIds.WorldToSolver, solver.worldToLocalMatrix);

            var renderParams = new RenderParams(material)
            {
                worldBounds = worldBounds,
                matProps = properties,
                shadowCastingMode = style.shadowCasting,
                receiveShadows = style.receiveShadows,
                layer = layer,
            };
            Graphics.RenderPrimitivesIndexed(renderParams, MeshTopology.Triangles, indices, indexCount, 0,
                instanceCount);
        }

        public void Dispose()
        {
            vertices?.Release();
            uvs?.Release();
            indices?.Release();
            bodyIndices?.Release();
            vertices = uvs = indices = bodyIndices = null;
            RenderingUtility.DestroyRuntimeObject(material);
        }
    }
}
