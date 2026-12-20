using System;
using System.Collections.Generic;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>Material and behaviour of a cloth (Flex §8).</summary>
    [Serializable]
    public struct ClothSettings
    {
        [Tooltip("Mass per area in kg/m². Cotton is about 0.15, canvas 0.4.")]
        [Min(1e-4f)]
        public float arealDensity;

        [Tooltip("Compliance of the edges in m/N (XPBD). 0 is inextensible.")]
        [Min(0f)]
        public float stretchCompliance;

        [Tooltip("Compliance of the distance across each edge in m/N. Higher bends more easily.")]
        [Min(0f)]
        public float bendCompliance;

        [Tooltip("Damping β of stretch and bending in N·s/m (XPBD Eq. 26); acts only with non-zero compliance.")]
        [Min(0f)]
        public float damping;

        [Tooltip("Long range attachments from every particle to its nearest pinned particle, along the cloth " +
            "(Kim et al. 2012). They stop the cloth from stretching under its own weight at few substeps.")]
        public bool tethers;

        [Tooltip("Particles of the cloth collide with each other (except mesh neighbours).")]
        public bool selfCollision;

        [Tooltip("Particle group (Flex §3). Give every cloth its own group, otherwise rest positions of different " +
            "cloths are compared and some contacts between them are skipped.")]
        [Range(0, ParticlePhase.GroupMask)]
        public int group;

        [Tooltip("Aerodynamic drag in kg/m³ (half air density times drag coefficient), see TriangleMeshProperties.")]
        [Min(0f)]
        public float drag;

        [Tooltip("Aerodynamic lift in kg/m³, see TriangleMeshProperties.")]
        [Min(0f)]
        public float lift;

        [Tooltip("Inflatable: target volume as a multiple of the rest volume (closed meshes only). 0 is open cloth.")]
        [Min(0f)]
        public float pressure;

        [Tooltip("Compliance of the volume constraint in m³/Pa. 0 is incompressible.")]
        [Min(0f)]
        public float volumeCompliance;

        [Tooltip("Force in N at which an edge tears; 0 never. A torn edge opens the cloth: the bending constraints " +
            "and triangles beside it are removed, and a closed cloth stops holding its volume (Flex Fig. 18, water " +
            "balloons). The edges of one cloth tear one at a time, at most one per time step. Tearable cloth gets " +
            "no tethers, which would hold torn pieces together.")]
        [Min(0f)]
        public float tearForce;

        public static ClothSettings Default => new()
        {
            arealDensity = 0.2f,
            stretchCompliance = 0f,
            bendCompliance = 1e-3f,
            damping = 0f,
            tethers = true,
            selfCollision = true,
            group = 1,
            drag = 0f,
            lift = 0f,
            pressure = 0f,
            volumeCompliance = 0f,
            tearForce = 0f,
        };
    }

    /// <summary>
    /// One cloth in a <see cref="SolverCore"/>: its particles, stretch, bending and tether constraints and its
    /// triangle mesh (aerodynamics, volume, normals). With a tear force, edges break under load (Flex Fig. 18): the
    /// solver removes the edge, and once the break has been read back this instance removes the bending constraints
    /// and triangles beside it, so the cloth opens there. Dispose removes everything again. Used by the
    /// <see cref="SolverCloth"/> component; usable on its own from code and tests.
    /// </summary>
    public sealed class ClothInstance : IDisposable
    {
        readonly SolverCore core;
        readonly int[] edgeIds;          // stretch constraint per topology edge, -1 once torn
        readonly int[] bendIds;          // bending constraint per bend pair, -1 once removed
        readonly int[] tetherIds;
        readonly Dictionary<int, int> edgeOfId = new();
        readonly bool[] triangleIntact;
        readonly List<int> removedScratch = new();
        Dictionary<long, int> edgeIndex;  // topology edge by its particle pair, built at the first tear
        readonly int[] pinnedParticles;
        readonly int phase;
        int triangleMesh;                // -1 once every triangle is torn
        bool disposed;

        /// <param name="meshToSolver">Transforms the topology's rest positions into solver space.</param>
        /// <param name="pinned">Topology particles that do not move (inverse mass 0).</param>
        public ClothInstance(SolverCore core, ClothTopology topology, Matrix4x4 meshToSolver, ClothSettings settings,
            IReadOnlyCollection<int> pinned)
        {
            this.core = core ?? throw new ArgumentNullException(nameof(core));
            Topology = topology ?? throw new ArgumentNullException(nameof(topology));
            Settings = settings;
            int n = topology.ParticleCount;

            Slots = new int[n];
            if (!core.TryAllocateParticles(Slots))
                throw new InvalidOperationException($"the solver has no room for {n} cloth particles");

            // Rest positions and masses in solver space (scale changes areas and lengths).
            RestPositions = new Vector3[n];
            for (int i = 0; i < n; i++)
                RestPositions[i] = meshToSolver.MultiplyPoint3x4(topology.Positions[i]);
            var isPinned = new bool[n];
            var pinnedList = new List<int>(pinned.Count);
            foreach (int p in pinned)
            {
                if (!isPinned[p])
                    pinnedList.Add(p);
                isPinned[p] = true;
            }
            pinnedParticles = pinnedList.ToArray();

            int[] triangles = topology.Triangles;
            var areas = new float[n];
            for (int t = 0; t < triangles.Length; t += 3)
            {
                Vector3 a = RestPositions[triangles[t]];
                float third = Vector3.Cross(RestPositions[triangles[t + 1]] - a, RestPositions[triangles[t + 2]] - a)
                    .magnitude / 6f;
                areas[triangles[t]] += third;
                areas[triangles[t + 1]] += third;
                areas[triangles[t + 2]] += third;
            }

            int flags = ParticlePhase.Hidden | (settings.selfCollision ? ParticlePhase.SelfCollide : 0);
            phase = ParticlePhase.Make(settings.group, flags);
            var states = new ParticleState[n];
            for (int i = 0; i < n; i++)
            {
                float mass = Mathf.Max(settings.arealDensity * areas[i], 1e-6f);
                states[i] = new ParticleState(RestPositions[i], isPinned[i] ? 0f : 1f / mass, phase);
            }
            core.WriteParticles(Slots, states);
            core.SetRestPositions(Slots, RestPositions);

            bool tearable = settings.tearForce > 0f;
            var edges = new DistanceConstraint[topology.Edges.Length];
            for (int i = 0; i < edges.Length; i++)
            {
                Vector2Int e = topology.Edges[i];
                edges[i] = new DistanceConstraint(Slots[e.x], Slots[e.y],
                    Vector3.Distance(RestPositions[e.x], RestPositions[e.y]), settings.stretchCompliance,
                    settings.damping)
                {
                    breakForce = settings.tearForce,
                    // One tear at a time: a balloon's skin is under nearly uniform tension, and without a group the
                    // edges that the release after a tear has not reached yet would tear with it (see breakGroup).
                    breakGroup = tearable ? Slots[0] + 1 : 0,
                };
            }
            edgeIds = new int[edges.Length];
            core.AddDistanceConstraints(edges, edgeIds);
            if (tearable)
            {
                for (int i = 0; i < edgeIds.Length; i++)
                    edgeOfId[edgeIds[i]] = i;
            }

            var bends = new DistanceConstraint[topology.BendPairs.Length];
            for (int i = 0; i < bends.Length; i++)
            {
                Vector2Int b = topology.BendPairs[i];
                bends[i] = new DistanceConstraint(Slots[b.x], Slots[b.y],
                    Vector3.Distance(RestPositions[b.x], RestPositions[b.y]), settings.bendCompliance,
                    settings.damping);
            }
            bendIds = new int[bends.Length];
            core.AddDistanceConstraints(bends, bendIds);

            var tethers = new List<DistanceConstraint>();
            if (settings.tethers && !tearable && pinned.Count > 0)
                AddTethers(tethers, pinned, isPinned);
            tetherIds = new int[tethers.Count];
            core.AddDistanceConstraints(tethers.ToArray(), tetherIds);

            triangleIntact = new bool[triangles.Length / 3];
            Array.Fill(triangleIntact, true);
            RestVolume = TriangleMeshUtility.SignedVolume(RestPositions, triangles);
            triangleMesh = AddTriangleMesh(MeshProperties(settings));
            if (tearable)
                core.DistanceConstraintsBroken += OnConstraintsBroken;
        }

        public ClothTopology Topology { get; }

        public ClothSettings Settings { get; private set; }

        /// <summary>Particle slot of every topology particle.</summary>
        public int[] Slots { get; }

        /// <summary>Rest positions in solver space.</summary>
        public Vector3[] RestPositions { get; }

        /// <summary>Volume enclosed at rest, in m³ (meaningful for closed meshes).</summary>
        public float RestVolume { get; }

        /// <summary>Triangle mesh id in the solver, -1 once every triangle is torn. Changes when the cloth tears.</summary>
        public int TriangleMesh => triangleMesh;

        /// <summary>Stretch, bending and tether constraints of this cloth, removed ones included.</summary>
        public int ConstraintCount => edgeIds.Length + bendIds.Length + tetherIds.Length;

        /// <summary>Edges torn so far.</summary>
        public int TornEdgeCount { get; private set; }

        /// <summary>Whether topology triangle t is still part of the cloth (false once an edge of it tore).</summary>
        public bool IsTriangleIntact(int t) => triangleIntact[t];

        /// <summary>
        /// Raised when edges have torn, with the topology triangles removed beside them. Breaks are read back
        /// asynchronously, so this arrives one or a few frames after the tear.
        /// </summary>
        public event Action<IReadOnlyList<int>> Torn;

        /// <summary>
        /// Changes aerodynamics and pressure while running; the other settings need a new instance. A torn cloth
        /// encloses no volume, so its pressure stays 0.
        /// </summary>
        public void SetAirAndPressure(float drag, float lift, float pressure, float volumeCompliance)
        {
            ClothSettings s = Settings;
            s.drag = drag;
            s.lift = lift;
            s.pressure = TornEdgeCount > 0 ? 0f : pressure;
            s.volumeCompliance = volumeCompliance;
            if (triangleMesh >= 0)
                core.SetTriangleMeshProperties(triangleMesh, MeshProperties(s));
            Settings = s;
        }

        /// <summary>Topology particles that are pinned.</summary>
        public IReadOnlyList<int> PinnedParticles => pinnedParticles;

        /// <summary>
        /// Moves the pinned particles to their rest positions under a new mesh-to-solver transform, for example when
        /// the object holding the cloth moved. They jump there at zero velocity and the cloth follows through its
        /// constraints, so move in small steps.
        /// </summary>
        public void MovePinned(Matrix4x4 meshToSolver)
        {
            if (disposed || core.IsDisposed || pinnedParticles.Length == 0)
                return;
            var slots = new int[pinnedParticles.Length];
            var states = new ParticleState[pinnedParticles.Length];
            for (int i = 0; i < pinnedParticles.Length; i++)
            {
                int p = pinnedParticles[i];
                slots[i] = Slots[p];
                states[i] = new ParticleState(meshToSolver.MultiplyPoint3x4(Topology.Positions[p]), 0f, phase);
            }
            core.WriteParticles(slots, states);
        }

        public void Dispose()
        {
            if (disposed)
                return;
            disposed = true;
            if (core.IsDisposed)
                return;

            core.DistanceConstraintsBroken -= OnConstraintsBroken;
            if (triangleMesh >= 0)
                core.RemoveTriangleMesh(triangleMesh);
            var ids = new List<int>(ConstraintCount);
            foreach (int id in edgeIds)
            {
                if (id >= 0)
                    ids.Add(id);
            }
            foreach (int id in bendIds)
            {
                if (id >= 0)
                    ids.Add(id);
            }
            ids.AddRange(tetherIds);
            core.RemoveDistanceConstraints(ids.ToArray());
            core.FreeParticles(Slots);
        }

        // The intact triangles as a new triangle mesh of the solver, or -1 if none is left.
        int AddTriangleMesh(TriangleMeshProperties properties)
        {
            int[] triangles = Topology.Triangles;
            var meshSlots = new List<int>(triangles.Length);
            for (int t = 0; t < triangleIntact.Length; t++)
            {
                if (!triangleIntact[t])
                    continue;
                for (int k = 0; k < 3; k++)
                    meshSlots.Add(Slots[triangles[3 * t + k]]);
            }
            return meshSlots.Count > 0 ? core.AddTriangleMesh(meshSlots.ToArray(), properties) : -1;
        }

        // Opens the cloth at torn edges: the solver has already removed the edge itself. The triangles beside it go,
        // with every bending constraint across one of their edges, since bending acts between two intact triangles.
        // The triangle mesh is rebuilt from the rest, without pressure: an open cloth encloses no volume.
        void OnConstraintsBroken(IReadOnlyList<int> ids)
        {
            removedScratch.Clear();
            var bendsToRemove = new List<int>();
            foreach (int id in ids)
            {
                if (!edgeOfId.TryGetValue(id, out int edge))
                    continue;
                edgeOfId.Remove(id);
                edgeIds[edge] = -1;
                TornEdgeCount++;
                RemoveBend(edge, bendsToRemove);
                Vector2Int sides = Topology.EdgeTriangles[edge];
                RemoveTriangle(sides.x, bendsToRemove);
                RemoveTriangle(sides.y, bendsToRemove);
            }
            if (bendsToRemove.Count > 0)
                core.RemoveDistanceConstraints(bendsToRemove.ToArray());
            if (removedScratch.Count == 0)
                return;

            if (triangleMesh >= 0)
                core.RemoveTriangleMesh(triangleMesh);
            ClothSettings s = Settings;
            s.pressure = 0f;
            Settings = s;
            triangleMesh = AddTriangleMesh(MeshProperties(s));
            Torn?.Invoke(removedScratch);
        }

        void RemoveTriangle(int t, List<int> bendsToRemove)
        {
            if (t < 0 || !triangleIntact[t])
                return;
            triangleIntact[t] = false;
            removedScratch.Add(t);
            int[] triangles = Topology.Triangles;
            for (int k = 0; k < 3; k++)
            {
                int edge = EdgeIndex(triangles[3 * t + k], triangles[3 * t + (k + 1) % 3]);
                if (edge >= 0)
                    RemoveBend(edge, bendsToRemove);
            }
        }

        void RemoveBend(int edge, List<int> bendsToRemove)
        {
            int bend = Topology.EdgeBendPairs[edge];
            if (bend < 0 || bendIds[bend] < 0)
                return;
            bendsToRemove.Add(bendIds[bend]);
            bendIds[bend] = -1;
        }

        int EdgeIndex(int a, int b)
        {
            if (edgeIndex == null)
            {
                edgeIndex = new Dictionary<long, int>(Topology.Edges.Length);
                for (int i = 0; i < Topology.Edges.Length; i++)
                    edgeIndex[EdgeKey(Topology.Edges[i].x, Topology.Edges[i].y)] = i;
            }
            return edgeIndex.TryGetValue(EdgeKey(a, b), out int index) ? index : -1;
        }

        static long EdgeKey(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;

        TriangleMeshProperties MeshProperties(ClothSettings s) => new()
        {
            drag = s.drag,
            lift = s.lift,
            pressure = s.pressure,
            restVolume = RestVolume,
            volumeCompliance = s.volumeCompliance,
        };

        void AddTethers(List<DistanceConstraint> constraints, IReadOnlyCollection<int> pinned, bool[] isPinned)
        {
            // Geodesic distances are measured on the solver-space rest shape, so scaled cloth tethers correctly.
            float[] distance = Topology.GeodesicDistances(new List<int>(pinned), out int[] nearest, RestPositions);
            for (int i = 0; i < distance.Length; i++)
            {
                if (isPinned[i] || nearest[i] < 0)
                    continue;
                constraints.Add(DistanceConstraint.Tether(Slots[nearest[i]], Slots[i], distance[i]));
            }
        }
    }
}
