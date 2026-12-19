using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>Procedural meshes for cloth.</summary>
    public static class ClothMeshes
    {
        /// <summary>
        /// A rectangular grid in the local XZ plane (normal +y), centred on the origin, with
        /// <paramref name="columns"/> × <paramref name="rows"/> quads split along alternating diagonals so the cloth
        /// has no preferred shear direction. UVs run from 0 to 1. Readable.
        /// </summary>
        public static Mesh Grid(float width, float depth, int columns, int rows)
        {
            columns = Mathf.Max(columns, 1);
            rows = Mathf.Max(rows, 1);
            var vertices = new Vector3[(columns + 1) * (rows + 1)];
            var uvs = new Vector2[vertices.Length];
            for (int r = 0; r <= rows; r++)
            for (int c = 0; c <= columns; c++)
            {
                int i = r * (columns + 1) + c;
                float u = (float)c / columns;
                float v = (float)r / rows;
                vertices[i] = new Vector3((u - 0.5f) * width, 0f, (v - 0.5f) * depth);
                uvs[i] = new Vector2(u, v);
            }

            var triangles = new int[columns * rows * 6];
            int t = 0;
            for (int r = 0; r < rows; r++)
            for (int c = 0; c < columns; c++)
            {
                int a = r * (columns + 1) + c;
                int b = a + 1;
                int d = a + columns + 1;
                int e = d + 1;
                // Clockwise seen from +y (Unity's front face).
                if (((r + c) & 1) == 0)
                {
                    triangles[t++] = a; triangles[t++] = d; triangles[t++] = e;
                    triangles[t++] = a; triangles[t++] = e; triangles[t++] = b;
                }
                else
                {
                    triangles[t++] = a; triangles[t++] = d; triangles[t++] = b;
                    triangles[t++] = b; triangles[t++] = d; triangles[t++] = e;
                }
            }

            var mesh = new Mesh { name = $"Cloth Grid {columns}x{rows}" };
            mesh.indexFormat = vertices.Length > 65535
                ? UnityEngine.Rendering.IndexFormat.UInt32
                : UnityEngine.Rendering.IndexFormat.UInt16;
            mesh.vertices = vertices;
            mesh.uv = uvs;
            mesh.triangles = triangles;
            mesh.RecalculateNormals();
            mesh.RecalculateBounds();
            return mesh;
        }

        /// <summary>
        /// A closed sphere made by subdividing an icosahedron <paramref name="subdivisions"/> times
        /// (20·4ⁿ triangles, 10·4ⁿ + 2 distinct positions), centred on the origin, outward-facing. Unlike a UV sphere
        /// its edges are all about the same length, so cloth made from it is equally stiff everywhere and inflates to
        /// a round shape under pressure (a UV sphere bulges at the equator because its many short edges near the
        /// poles are stiffer). UVs are a longitude/latitude projection; the vertices along the seam are duplicated so
        /// textures do not wrap backwards, and the cloth welds the duplicates into one particle. Readable.
        /// </summary>
        public static Mesh Icosphere(float radius, int subdivisions)
        {
            subdivisions = Mathf.Clamp(subdivisions, 0, 6);
            float phi = (1f + Mathf.Sqrt(5f)) * 0.5f;
            var positions = new System.Collections.Generic.List<Vector3>
            {
                new(-1f, phi, 0f), new(1f, phi, 0f), new(-1f, -phi, 0f), new(1f, -phi, 0f),
                new(0f, -1f, phi), new(0f, 1f, phi), new(0f, -1f, -phi), new(0f, 1f, -phi),
                new(phi, 0f, -1f), new(phi, 0f, 1f), new(-phi, 0f, -1f), new(-phi, 0f, 1f),
            };
            // Turn the icosahedron so that two opposite corners (5 and 6) sit exactly on the poles. Otherwise a
            // triangle would enclose a pole, and no longitude/latitude UVs can unwrap such a triangle.
            const int north = 5, south = 6;
            Quaternion toPoles = Quaternion.FromToRotation(positions[north].normalized, Vector3.up);
            for (int i = 0; i < positions.Count; i++) positions[i] = (toPoles * positions[i]).normalized;
            positions[north] = Vector3.up;
            positions[south] = Vector3.down;
            var faces = new System.Collections.Generic.List<int>
            {
                0, 11, 5, 0, 5, 1, 0, 1, 7, 0, 7, 10, 0, 10, 11, 1, 5, 9, 5, 11, 4, 11, 10, 2, 10, 7, 6, 7, 1, 8,
                3, 9, 4, 3, 4, 2, 3, 2, 6, 3, 6, 8, 3, 8, 9, 4, 9, 5, 2, 4, 11, 6, 2, 10, 8, 6, 7, 9, 8, 1,
            };

            for (int level = 0; level < subdivisions; level++)
            {
                var midpoints = new System.Collections.Generic.Dictionary<long, int>();
                var next = new System.Collections.Generic.List<int>(faces.Count * 4);
                int Midpoint(int a, int b)
                {
                    long key = a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
                    if (midpoints.TryGetValue(key, out int index)) return index;
                    index = positions.Count;
                    positions.Add(((positions[a] + positions[b]) * 0.5f).normalized);
                    midpoints.Add(key, index);
                    return index;
                }

                for (int f = 0; f < faces.Count; f += 3)
                {
                    int a = faces[f], b = faces[f + 1], c = faces[f + 2];
                    int ab = Midpoint(a, b), bc = Midpoint(b, c), ca = Midpoint(c, a);
                    next.AddRange(new[] { a, ab, ca, b, bc, ab, c, ca, bc, ab, bc, ca });
                }

                faces = next;
            }

            // Make every triangle face outward in Unity's convention, where cross(b - a, c - a) is the front normal.
            for (int f = 0; f < faces.Count; f += 3)
            {
                Vector3 a = positions[faces[f]], b = positions[faces[f + 1]], c = positions[faces[f + 2]];
                if (Vector3.Dot(Vector3.Cross(b - a, c - a), a + b + c) < 0f)
                    (faces[f + 1], faces[f + 2]) = (faces[f + 2], faces[f + 1]);
            }

            var uvs = new System.Collections.Generic.List<Vector2>(positions.Count);
            foreach (var p in positions)
                uvs.Add(new Vector2(0.5f + Mathf.Atan2(p.z, p.x) / (2f * Mathf.PI), Mathf.Acos(-p.y) / Mathf.PI));

            // Split the seam: a triangle spanning more than half the longitude range wraps around u = 0/1, so its
            // vertices on the low side get copies with u + 1. The poles have no longitude and are left out here.
            var wrapped = new System.Collections.Generic.Dictionary<int, int>();
            for (int f = 0; f < faces.Count; f += 3)
            {
                float uMin = float.MaxValue, uMax = float.MinValue;
                for (int k = 0; k < 3; k++)
                {
                    int v = faces[f + k];
                    if (v == north || v == south) continue;
                    uMin = Mathf.Min(uMin, uvs[v].x);
                    uMax = Mathf.Max(uMax, uvs[v].x);
                }

                if (uMax - uMin <= 0.5f) continue;
                for (int k = 0; k < 3; k++)
                {
                    int v = faces[f + k];
                    if (v == north || v == south || uvs[v].x >= 0.5f) continue;
                    if (!wrapped.TryGetValue(v, out int copy))
                    {
                        copy = positions.Count;
                        positions.Add(positions[v]);
                        uvs.Add(uvs[v] + Vector2.right);
                        wrapped.Add(v, copy);
                    }

                    faces[f + k] = copy;
                }
            }

            // Each triangle at a pole gets its own copy of the pole vertex, at the mean longitude of its other two
            // vertices (as a UV sphere does).
            for (int f = 0; f < faces.Count; f += 3)
            {
                for (int k = 0; k < 3; k++)
                {
                    int v = faces[f + k];
                    if (v != north && v != south) continue;
                    float u = 0.5f * (uvs[faces[f + (k + 1) % 3]].x + uvs[faces[f + (k + 2) % 3]].x);
                    faces[f + k] = positions.Count;
                    positions.Add(positions[v]);
                    uvs.Add(new Vector2(u, uvs[v].y));
                }
            }

            var vertices = new Vector3[positions.Count];
            var normals = new Vector3[positions.Count];
            for (int i = 0; i < vertices.Length; i++)
            {
                normals[i] = positions[i];
                vertices[i] = positions[i] * radius;
            }

            var mesh = new Mesh { name = $"Cloth Icosphere {subdivisions}" };
            mesh.indexFormat = vertices.Length > 65535
                ? UnityEngine.Rendering.IndexFormat.UInt32
                : UnityEngine.Rendering.IndexFormat.UInt16;
            mesh.vertices = vertices;
            mesh.normals = normals;
            mesh.SetUVs(0, uvs);
            mesh.SetTriangles(faces, 0);
            mesh.RecalculateBounds();
            return mesh;
        }
    }
}
