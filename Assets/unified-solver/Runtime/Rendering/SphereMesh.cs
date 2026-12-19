using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver.Rendering
{
    /// <summary>Builds a unit UV sphere whose normals equal its vertex positions.</summary>
    static class SphereMesh
    {
        public static Mesh Create(int segments)
        {
            segments = Mathf.Max(segments, 3);
            int rings = Mathf.Max(segments / 2, 2);

            var vertices = new Vector3[(rings + 1) * (segments + 1)];
            for (int ring = 0; ring <= rings; ring++)
            {
                float theta = Mathf.PI * ring / rings;
                float y = Mathf.Cos(theta);
                float r = Mathf.Sin(theta);
                for (int seg = 0; seg <= segments; seg++)
                {
                    float phi = 2f * Mathf.PI * seg / segments;
                    vertices[ring * (segments + 1) + seg] = new Vector3(r * Mathf.Cos(phi), y, r * Mathf.Sin(phi));
                }
            }

            var indices = new int[rings * segments * 6];
            int k = 0;
            for (int ring = 0; ring < rings; ring++)
            {
                for (int seg = 0; seg < segments; seg++)
                {
                    int a = ring * (segments + 1) + seg;
                    int b = a + segments + 1;
                    indices[k++] = a;
                    indices[k++] = a + 1;
                    indices[k++] = b;
                    indices[k++] = a + 1;
                    indices[k++] = b + 1;
                    indices[k++] = b;
                }
            }

            var mesh = new Mesh { name = "UnifiedSolver.Sphere", hideFlags = HideFlags.HideAndDontSave };
            mesh.indexFormat = vertices.Length > 65535 ? IndexFormat.UInt32 : IndexFormat.UInt16;
            mesh.vertices = vertices;
            mesh.normals = vertices;
            mesh.triangles = indices;
            mesh.bounds = new Bounds(Vector3.zero, Vector3.one * 2f);
            mesh.UploadMeshData(markNoLongerReadable: true);
            return mesh;
        }
    }
}
