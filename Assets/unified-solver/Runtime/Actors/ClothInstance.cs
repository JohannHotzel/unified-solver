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
        };
    }

    /// <summary>
    /// One cloth in a <see cref="SolverCore"/>: its particles, stretch, bending and tether constraints and its
    /// triangle mesh (aerodynamics, volume, normals). Dispose removes everything again. Used by the
    /// <see cref="SolverCloth"/> component; usable on its own from code and tests.
    /// </summary>
    public sealed class ClothInstance : IDisposable
    {
        readonly SolverCore core;
        readonly int[] constraintIds;
        readonly int[] pinnedParticles;
        readonly int phase;
        readonly int triangleMesh;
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

            var constraints = new List<DistanceConstraint>();
            foreach (Vector2Int e in topology.Edges)
            {
                constraints.Add(new DistanceConstraint(Slots[e.x], Slots[e.y],
                    Vector3.Distance(RestPositions[e.x], RestPositions[e.y]), settings.stretchCompliance,
                    settings.damping));
            }
            foreach (Vector2Int b in topology.BendPairs)
            {
                constraints.Add(new DistanceConstraint(Slots[b.x], Slots[b.y],
                    Vector3.Distance(RestPositions[b.x], RestPositions[b.y]), settings.bendCompliance,
                    settings.damping));
            }
            if (settings.tethers && pinned.Count > 0)
                AddTethers(constraints, pinned, isPinned);

            var ids = new int[constraints.Count];
            core.AddDistanceConstraints(constraints.ToArray(), ids);
            constraintIds = ids;

            var meshSlots = new int[triangles.Length];
            for (int i = 0; i < triangles.Length; i++)
                meshSlots[i] = Slots[triangles[i]];
            RestVolume = TriangleMeshUtility.SignedVolume(RestPositions, triangles);
            triangleMesh = core.AddTriangleMesh(meshSlots, MeshProperties(settings));
        }

        public ClothTopology Topology { get; }

        public ClothSettings Settings { get; private set; }

        /// <summary>Particle slot of every topology particle.</summary>
        public int[] Slots { get; }

        /// <summary>Rest positions in solver space.</summary>
        public Vector3[] RestPositions { get; }

        /// <summary>Volume enclosed at rest, in m³ (meaningful for closed meshes).</summary>
        public float RestVolume { get; }

        public int TriangleMesh => triangleMesh;

        /// <summary>Stretch, bending and tether constraints of this cloth.</summary>
        public int ConstraintCount => constraintIds.Length;

        /// <summary>Changes aerodynamics and pressure while running; the other settings need a new instance.</summary>
        public void SetAirAndPressure(float drag, float lift, float pressure, float volumeCompliance)
        {
            ClothSettings s = Settings;
            s.drag = drag;
            s.lift = lift;
            s.pressure = pressure;
            s.volumeCompliance = volumeCompliance;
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

            core.RemoveTriangleMesh(triangleMesh);
            core.RemoveDistanceConstraints(constraintIds);
            core.FreeParticles(Slots);
        }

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
