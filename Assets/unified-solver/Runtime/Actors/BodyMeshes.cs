using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>Procedural render meshes for bodies, matching the shapes of <see cref="BodyShape"/>.</summary>
    public static class BodyMeshes
    {
        /// <summary>A box centred on the origin with flat faces, 0..1 UVs per face. Readable.</summary>
        public static Mesh Box(Vector3 size)
        {
            Vector3 h = 0.5f * size;
            var vertices = new Vector3[24];
            var normals = new Vector3[24];
            var uvs = new Vector2[24];
            var triangles = new int[36];
            Vector3[] faceNormals = { Vector3.right, Vector3.left, Vector3.up, Vector3.down, Vector3.forward, Vector3.back };
            for (int f = 0; f < 6; f++)
            {
                Vector3 n = faceNormals[f];
                // Two tangents with u × v = n; the corners below run from (-u, -v) through (+u, -v) to (-u, +v).
                Vector3 u = Mathf.Abs(n.y) > 0.5f ? Vector3.right : Vector3.Cross(Vector3.up, n);
                Vector3 v = Vector3.Cross(n, u);
                for (int c = 0; c < 4; c++)
                {
                    float su = c == 1 || c == 2 ? 1f : -1f;
                    float sv = c >= 2 ? 1f : -1f;
                    Vector3 p = n + su * u + sv * v;
                    vertices[4 * f + c] = Vector3.Scale(p, h);
                    normals[4 * f + c] = n;
                    uvs[4 * f + c] = new Vector2(0.5f + 0.5f * su, 0.5f + 0.5f * sv);
                }
                // Front faces in Unity have (b - a) × (c - a) pointing at the viewer, here along n.
                triangles[6 * f + 0] = 4 * f;
                triangles[6 * f + 1] = 4 * f + 1;
                triangles[6 * f + 2] = 4 * f + 2;
                triangles[6 * f + 3] = 4 * f;
                triangles[6 * f + 4] = 4 * f + 2;
                triangles[6 * f + 5] = 4 * f + 3;
            }

            var mesh = new Mesh { name = "Box" };
            mesh.SetVertices(vertices);
            mesh.SetNormals(normals);
            mesh.SetUVs(0, uvs);
            mesh.SetTriangles(triangles, 0);
            mesh.RecalculateBounds();
            return mesh;
        }

        /// <summary>
        /// A ring around the y axis like <see cref="BodyShape.Torus"/>: <paramref name="segments"/> around the axis,
        /// <paramref name="sides"/> around the tube. UVs follow the two angles. Readable.
        /// </summary>
        public static Mesh Torus(float majorRadius, float minorRadius, int segments = 48, int sides = 16)
        {
            segments = Mathf.Max(segments, 3);
            sides = Mathf.Max(sides, 3);
            int columns = segments + 1;
            int rows = sides + 1;
            var vertices = new Vector3[columns * rows];
            var normals = new Vector3[vertices.Length];
            var uvs = new Vector2[vertices.Length];
            for (int i = 0; i < columns; i++)
            {
                float a = 2f * Mathf.PI * i / segments;
                var radial = new Vector3(Mathf.Cos(a), 0f, Mathf.Sin(a));
                for (int j = 0; j < rows; j++)
                {
                    float b = 2f * Mathf.PI * j / sides;
                    Vector3 n = Mathf.Cos(b) * radial + Mathf.Sin(b) * Vector3.up;
                    int index = i * rows + j;
                    vertices[index] = majorRadius * radial + minorRadius * n;
                    normals[index] = n;
                    uvs[index] = new Vector2((float)i / segments, (float)j / sides);
                }
            }

            var triangles = new int[segments * sides * 6];
            int t = 0;
            for (int i = 0; i < segments; i++)
            {
                for (int j = 0; j < sides; j++)
                {
                    int a = i * rows + j;
                    int b = (i + 1) * rows + j;
                    // (b - a) × (c - a) points out of the tube: Unity's front face.
                    triangles[t++] = a;
                    triangles[t++] = a + 1;
                    triangles[t++] = b;
                    triangles[t++] = b;
                    triangles[t++] = a + 1;
                    triangles[t++] = b + 1;
                }
            }

            var mesh = new Mesh { name = "Torus" };
            mesh.SetVertices(vertices);
            mesh.SetNormals(normals);
            mesh.SetUVs(0, uvs);
            mesh.SetTriangles(triangles, 0);
            mesh.RecalculateBounds();
            return mesh;
        }
    }
}
