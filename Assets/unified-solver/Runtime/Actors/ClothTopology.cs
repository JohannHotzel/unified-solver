using System;
using System.Collections.Generic;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// Particles and constraint pairs of a cloth built from a triangle mesh (Flex §8): one particle per welded
    /// vertex, a stretch constraint along every edge and a bending constraint across every edge between two
    /// triangles (the vertices opposite the edge). Tethers to pinned particles use geodesic distances along the
    /// edges (long range attachments, Kim et al. 2012). Building is linear in the mesh size plus a Dijkstra search
    /// for tethers, so it runs when the cloth is created instead of being baked.
    /// </summary>
    public sealed class ClothTopology
    {
        /// <summary>Rest position of every particle, in the mesh's space.</summary>
        public Vector3[] Positions { get; private set; }

        /// <summary>Area represented by each particle: a third of every adjacent triangle (lumped mass).</summary>
        public float[] Areas { get; private set; }

        /// <summary>Particle indices, three per triangle. Degenerate triangles are dropped.</summary>
        public int[] Triangles { get; private set; }

        /// <summary>For every triangle, the index of the source mesh triangle it came from.</summary>
        public int[] TriangleSources { get; private set; }

        /// <summary>For every vertex of the source mesh, the particle it was welded into.</summary>
        public int[] VertexToParticle { get; private set; }

        public Vector2Int[] Edges { get; private set; }

        /// <summary>Pairs of vertices opposite an edge shared by two triangles.</summary>
        public Vector2Int[] BendPairs { get; private set; }

        /// <summary>For every edge, the triangles on either side of it (-1 where there is none).</summary>
        public Vector2Int[] EdgeTriangles { get; private set; }

        /// <summary>For every edge, the index of the bending pair across it in <see cref="BendPairs"/>, or -1.</summary>
        public int[] EdgeBendPairs { get; private set; }

        public int ParticleCount => Positions.Length;

        /// <summary>Builds the topology of all submeshes. The mesh must be readable.</summary>
        public static ClothTopology FromMesh(Mesh mesh)
        {
            if (mesh == null)
                throw new ArgumentNullException(nameof(mesh));
            if (!mesh.isReadable)
                throw new ArgumentException($"mesh '{mesh.name}' is not readable; enable Read/Write in its import settings");
            return FromTriangles(mesh.vertices, mesh.triangles);
        }

        /// <summary>
        /// Builds the topology of a triangle list. Vertices closer than 10⁻⁶ of the mesh size are welded into one
        /// particle, so UV seams and split normals do not cut the cloth.
        /// </summary>
        public static ClothTopology FromTriangles(Vector3[] vertices, int[] triangles)
        {
            if (vertices == null || triangles == null || triangles.Length % 3 != 0)
                throw new ArgumentException("needs vertices and three indices per triangle");

            var topology = new ClothTopology();
            topology.Weld(vertices, triangles);
            topology.BuildEdges();
            return topology;
        }

        void Weld(Vector3[] vertices, int[] sourceTriangles)
        {
            var bounds = new Bounds(vertices.Length > 0 ? vertices[0] : Vector3.zero, Vector3.zero);
            foreach (Vector3 v in vertices)
                bounds.Encapsulate(v);
            float cell = Mathf.Max(bounds.size.magnitude * 1e-6f, 1e-9f);

            var lookup = new Dictionary<Vector3Int, int>();
            var positions = new List<Vector3>();
            VertexToParticle = new int[vertices.Length];
            for (int i = 0; i < vertices.Length; i++)
            {
                Vector3 v = vertices[i];
                var key = new Vector3Int(Mathf.RoundToInt(v.x / cell), Mathf.RoundToInt(v.y / cell),
                    Mathf.RoundToInt(v.z / cell));
                if (!lookup.TryGetValue(key, out int particle))
                {
                    particle = positions.Count;
                    positions.Add(v);
                    lookup.Add(key, particle);
                }
                VertexToParticle[i] = particle;
            }
            Positions = positions.ToArray();

            var triangles = new List<int>(sourceTriangles.Length);
            var sources = new List<int>(sourceTriangles.Length / 3);
            Areas = new float[Positions.Length];
            for (int t = 0; t < sourceTriangles.Length; t += 3)
            {
                int a = VertexToParticle[sourceTriangles[t]];
                int b = VertexToParticle[sourceTriangles[t + 1]];
                int c = VertexToParticle[sourceTriangles[t + 2]];
                if (a == b || b == c || a == c)
                    continue;
                triangles.Add(a);
                triangles.Add(b);
                triangles.Add(c);
                sources.Add(t / 3);
                float third = Vector3.Cross(Positions[b] - Positions[a], Positions[c] - Positions[a]).magnitude / 6f;
                Areas[a] += third;
                Areas[b] += third;
                Areas[c] += third;
            }
            Triangles = triangles.ToArray();
            TriangleSources = sources.ToArray();
        }

        void BuildEdges()
        {
            // Opposite vertices and triangles per undirected edge; an edge between two triangles yields a bending pair.
            var opposite = new Dictionary<long, (int first, int second, int count, int firstTriangle,
                int secondTriangle)>();
            for (int t = 0; t < Triangles.Length; t += 3)
            {
                for (int k = 0; k < 3; k++)
                {
                    int a = Triangles[t + k];
                    int b = Triangles[t + (k + 1) % 3];
                    int o = Triangles[t + (k + 2) % 3];
                    long key = EdgeKey(a, b);
                    opposite[key] = opposite.TryGetValue(key, out var entry)
                        ? (entry.first, o, entry.count + 1, entry.firstTriangle, t / 3)
                        : (o, -1, 1, t / 3, -1);
                }
            }

            var edges = new List<Vector2Int>(opposite.Count);
            var bendPairs = new List<Vector2Int>();
            var edgeTriangles = new List<Vector2Int>(opposite.Count);
            var edgeBendPairs = new List<int>(opposite.Count);
            foreach (var pair in opposite)
            {
                int a = (int)(pair.Key >> 32);
                int b = (int)(pair.Key & 0xffffffff);
                edges.Add(new Vector2Int(a, b));
                var entry = pair.Value;
                // An edge of more than two triangles (non-manifold) keeps the first two.
                edgeTriangles.Add(new Vector2Int(entry.firstTriangle, entry.secondTriangle));
                int bend = -1;
                if (entry.count == 2 && entry.first != entry.second && !opposite.ContainsKey(EdgeKey(entry.first, entry.second)))
                {
                    bend = bendPairs.Count;
                    bendPairs.Add(new Vector2Int(entry.first, entry.second));
                }
                edgeBendPairs.Add(bend);
            }
            Edges = edges.ToArray();
            BendPairs = bendPairs.ToArray();
            EdgeTriangles = edgeTriangles.ToArray();
            EdgeBendPairs = edgeBendPairs.ToArray();
        }

        /// <summary>
        /// Shortest distance along the edges from every particle to the nearest of <paramref name="sources"/>
        /// (Dijkstra with several sources) and which source that is; infinity and -1 where none is reachable.
        /// Edge lengths come from <paramref name="positions"/> if given (for example the scaled rest shape),
        /// otherwise from <see cref="Positions"/>.
        /// </summary>
        public float[] GeodesicDistances(IReadOnlyList<int> sources, out int[] nearestSource,
            Vector3[] positions = null)
        {
            positions ??= Positions;
            int n = Positions.Length;
            if (positions.Length != n)
                throw new ArgumentException("one position per particle is required", nameof(positions));
            var adjacencyStart = new int[n + 1];
            foreach (Vector2Int e in Edges)
            {
                adjacencyStart[e.x + 1]++;
                adjacencyStart[e.y + 1]++;
            }
            for (int i = 0; i < n; i++)
                adjacencyStart[i + 1] += adjacencyStart[i];
            var adjacency = new int[adjacencyStart[n]];
            var fill = new int[n];
            foreach (Vector2Int e in Edges)
            {
                adjacency[adjacencyStart[e.x] + fill[e.x]++] = e.y;
                adjacency[adjacencyStart[e.y] + fill[e.y]++] = e.x;
            }

            var distance = new float[n];
            nearestSource = new int[n];
            Array.Fill(distance, float.PositiveInfinity);
            Array.Fill(nearestSource, -1);
            var queue = new MinHeap();
            foreach (int s in sources)
            {
                distance[s] = 0f;
                nearestSource[s] = s;
                queue.Push(0f, s);
            }

            while (queue.TryPop(out float d, out int i))
            {
                if (d > distance[i])
                    continue;
                for (int k = adjacencyStart[i]; k < adjacencyStart[i + 1]; k++)
                {
                    int j = adjacency[k];
                    float candidate = d + Vector3.Distance(positions[i], positions[j]);
                    if (candidate < distance[j])
                    {
                        distance[j] = candidate;
                        nearestSource[j] = nearestSource[i];
                        queue.Push(candidate, j);
                    }
                }
            }
            return distance;
        }

        // Binary min-heap of (priority, item); the .NET PriorityQueue is not available in Unity's profile.
        sealed class MinHeap
        {
            readonly List<(float priority, int item)> heap = new();

            public void Push(float priority, int item)
            {
                heap.Add((priority, item));
                int i = heap.Count - 1;
                while (i > 0)
                {
                    int parent = (i - 1) / 2;
                    if (heap[parent].priority <= heap[i].priority)
                        break;
                    (heap[parent], heap[i]) = (heap[i], heap[parent]);
                    i = parent;
                }
            }

            public bool TryPop(out float priority, out int item)
            {
                if (heap.Count == 0)
                {
                    priority = 0f;
                    item = -1;
                    return false;
                }

                (priority, item) = heap[0];
                int last = heap.Count - 1;
                heap[0] = heap[last];
                heap.RemoveAt(last);
                int i = 0;
                while (true)
                {
                    int smallest = i;
                    int left = 2 * i + 1;
                    int right = left + 1;
                    if (left < heap.Count && heap[left].priority < heap[smallest].priority)
                        smallest = left;
                    if (right < heap.Count && heap[right].priority < heap[smallest].priority)
                        smallest = right;
                    if (smallest == i)
                        break;
                    (heap[smallest], heap[i]) = (heap[i], heap[smallest]);
                    i = smallest;
                }
                return true;
            }
        }

        static long EdgeKey(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
    }
}
