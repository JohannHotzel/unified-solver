using System;
using System.Collections.Generic;
using UnifiedSolver.Rendering;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>
    /// Simulates a rope between two points in a <see cref="Solver"/> and draws it as a tube, with an optional
    /// weight at its end (Flex §8). Pinned ends follow this transform. Links can break (see
    /// <see cref="RopeSettings.breakForce"/>); the tube then opens at the break. The rope is created when the solver's
    /// core is, and removed when this component is disabled.
    /// </summary>
    [AddComponentMenu("Unified Solver/Rope")]
    public sealed class SolverRope : MonoBehaviour
    {
        const float FreeExtent = 100f;
        const int WeightSegments = 16;

        [Tooltip("Solver to simulate in. Empty: the Solver on this object or a parent, else the first in the scene.")]
        [SerializeField]
        Solver solver;

        [Tooltip("Start of the straight rest shape, local to this transform.")]
        [SerializeField]
        Vector3 start = Vector3.zero;

        [Tooltip("End of the straight rest shape, local to this transform.")]
        [SerializeField]
        Vector3 end = new(0f, -2f, 0f);

        [Tooltip("Particles along the rope, both ends included. A spacing of about the particle diameter keeps the " +
            "rope closed for collisions.")]
        [Min(2)]
        [SerializeField]
        int particleCount = 41;

        [SerializeField]
        RopeSettings settings = RopeSettings.Default;

        [SerializeField]
        bool pinStart = true;

        [SerializeField]
        bool pinEnd;

        [Tooltip("Extra mass in kg at the end, drawn as a sphere of the particle radius.")]
        [Min(0f)]
        [SerializeField]
        float endMass;

        [Header("Rendering")]
        [Tooltip("Radius of the tube in m. 0 uses the particle radius, which is what the rope collides with.")]
        [Min(0f)]
        [SerializeField]
        float radius;

        [Range(3, 24)]
        [SerializeField]
        int sides = 10;

        [Tooltip("Rings per link. The tube follows a Catmull-Rom spline through the particles, so more rings look " +
            "rounder where the rope bends.")]
        [Range(1, 8)]
        [SerializeField]
        int ringsPerLink = 4;

        [SerializeField]
        SolverMeshStyle style = SolverMeshStyle.Default;

        [SerializeField]
        Color weightColor = new(0.22f, 0.22f, 0.25f);

        RopeInstance instance;
        SolverMeshDrawer drawer;
        Vector3[] sphereOffsets;
        int[] sphereIndices;
        int[] indexScratch = Array.Empty<int>();
        int tubeIndexCount;
        Vector3 pinnedStart;
        Vector3 pinnedEnd;
        Bounds solverBounds;
        int ringSides;
        int ringSubdivisions;
        bool hasWeight;
        bool broken;

        /// <summary>The rope in the solver, or null while there is none.</summary>
        public RopeInstance Instance => instance;

        public Solver Solver => solver;

        public RopeSettings Settings => settings;

        /// <summary>Raised with the indices of links that broke (link i joins particles i and i + 1).</summary>
        public event Action<IReadOnlyList<int>> LinksBroken;

        /// <summary>Removes the rope and creates it again in its rest shape, with the current settings.</summary>
        public void Rebuild()
        {
            if (isActiveAndEnabled && solver != null && solver.Core != null)
                Create(solver.Core);
        }

        void OnEnable()
        {
            if (solver == null)
                solver = GetComponentInParent<Solver>() ?? FindAnyObjectByType<Solver>();
            if (solver == null)
            {
                Debug.LogWarning("SolverRope found no Solver.", this);
                return;
            }

            solver.CoreCreated += Create;
            if (solver.Core != null)
                Create(solver.Core);
        }

        void OnDisable()
        {
            if (solver != null)
                solver.CoreCreated -= Create;
            Release();
        }

        void Create(SolverCore core)
        {
            Release();
            int n = Mathf.Max(particleCount, 2);
            (pinnedStart, pinnedEnd) = EndsInSolverSpace();
            var points = new Vector3[n];
            for (int i = 0; i < n; i++)
                points[i] = Vector3.Lerp(pinnedStart, pinnedEnd, (float)i / (n - 1));

            try
            {
                instance = new RopeInstance(core, points, settings, endMass, pinStart, pinEnd);
            }
            catch (Exception e) when (e is ArgumentException or InvalidOperationException)
            {
                Debug.LogError($"SolverRope '{name}' could not be created: {e.Message}", this);
                return;
            }
            instance.LinksBroken += OnLinksBroken;
            broken = false;

            // Fixed for the lifetime of this rope, so inspector edits apply with the next Rebuild.
            hasWeight = endMass > 0f;
            ringSides = sides;
            ringSubdivisions = ringsPerLink;
            if (hasWeight && sphereOffsets == null)
                BuildSphere();
            drawer = new SolverMeshDrawer($"UnifiedSolver.Rope.{name}", CullMode.Back);
            drawer.SetRope(instance.Slots, ringSides, ringSubdivisions, hasWeight ? sphereOffsets : null);
            UpdateTopology();

            float length = Vector3.Distance(pinnedStart, pinnedEnd) + 2f * core.Settings.particleRadius;
            solverBounds = pinStart || pinEnd
                ? new Bounds(pinStart ? pinnedStart : pinnedEnd, Vector3.one * (2.2f * length))
                : new Bounds(Vector3.zero, Vector3.one * (2f * FreeExtent));
        }

        void Release()
        {
            if (instance != null)
                instance.LinksBroken -= OnLinksBroken;
            instance?.Dispose();
            instance = null;
            drawer?.Dispose();
            drawer = null;
        }

        void OnLinksBroken(IReadOnlyList<int> links)
        {
            // A broken piece can fall anywhere.
            if (!broken)
            {
                broken = true;
                solverBounds = new Bounds(Vector3.zero, Vector3.one * (2f * FreeExtent));
            }
            UpdateTopology();
            LinksBroken?.Invoke(links);
        }

        void LateUpdate()
        {
            SolverCore core = solver != null ? solver.Core : null;
            if (instance == null || core == null)
                return;

            (Vector3 s, Vector3 e) = EndsInSolverSpace();
            if ((pinStart && s != pinnedStart) || (pinEnd && e != pinnedEnd))
            {
                pinnedStart = s;
                pinnedEnd = e;
                instance.MovePins(s, e);
            }

            float particleRadius = core.Settings.particleRadius;
            int sphereVertices = hasWeight ? sphereOffsets.Length : 0;
            drawer.UpdateRope(core, instance.Slots.Length, ringSides, ringSubdivisions,
                radius > 0f ? radius : particleRadius,
                sphereVertices, particleRadius);

            Bounds world = RenderingUtility.TransformBounds(solver.transform.localToWorldMatrix, solverBounds);
            drawer.Draw(solver.transform, style, world, gameObject.layer, 0, tubeIndexCount);
            if (sphereVertices > 0)
            {
                drawer.Draw(solver.transform, style, world, gameObject.layer, tubeIndexCount,
                    drawer.IndexCount - tubeIndexCount, weightColor);
            }
        }

        (Vector3, Vector3) EndsInSolverSpace()
        {
            Matrix4x4 m = solver.transform.worldToLocalMatrix * transform.localToWorldMatrix;
            return (m.MultiplyPoint3x4(start), m.MultiplyPoint3x4(end));
        }

        // Tube quads between consecutive rings along intact links, a cap at both ends of every piece, then the weight
        // sphere. Ring r holds the vertices r * sides .. r * sides + sides - 1, counter-clockwise around the tangent,
        // so outward faces are front faces; particle i has ring i * subdivisions.
        void UpdateTopology()
        {
            bool[] intact = instance.IsLinkIntact;
            int n = instance.Slots.Length;
            int sides = ringSides;
            int subdivisions = ringSubdivisions;
            int capIndices = 3 * (sides - 2);
            int maxIndices = (n - 1) * subdivisions * sides * 6 + 2 * n * capIndices +
                (hasWeight ? sphereIndices.Length : 0);
            if (indexScratch.Length < maxIndices)
                indexScratch = new int[maxIndices];
            int[] idx = indexScratch;
            int count = 0;

            var neighbors = new Vector2Int[n];
            for (int i = 0; i < n; i++)
            {
                bool hasPrevious = i > 0 && intact[i - 1];
                bool hasNext = i < n - 1 && intact[i];
                neighbors[i] = new Vector2Int(hasPrevious ? i - 1 : i, hasNext ? i + 1 : i);
                int particleRing = i * subdivisions * sides;

                if (hasNext)
                {
                    for (int r = 0; r < subdivisions; r++)
                    {
                        int ring = particleRing + r * sides;
                        int next = ring + sides;
                        for (int k = 0; k < sides; k++)
                        {
                            int k1 = (k + 1) % sides;
                            idx[count++] = ring + k;
                            idx[count++] = ring + k1;
                            idx[count++] = next + k;
                            idx[count++] = ring + k1;
                            idx[count++] = next + k1;
                            idx[count++] = next + k;
                        }
                    }
                }
                if (!hasPrevious)
                {
                    for (int k = 1; k < sides - 1; k++)
                    {
                        idx[count++] = particleRing;
                        idx[count++] = particleRing + k + 1;
                        idx[count++] = particleRing + k;
                    }
                }
                if (!hasNext)
                {
                    for (int k = 1; k < sides - 1; k++)
                    {
                        idx[count++] = particleRing;
                        idx[count++] = particleRing + k;
                        idx[count++] = particleRing + k + 1;
                    }
                }
            }
            tubeIndexCount = count;

            if (hasWeight)
            {
                int sphereStart = ((n - 1) * subdivisions + 1) * sides;
                foreach (int s in sphereIndices)
                    idx[count++] = sphereStart + s;
            }
            drawer.SetIndices(idx, count);
            drawer.SetRopeNeighbors(neighbors);
        }

        void BuildSphere()
        {
            Mesh sphere = SphereMesh.Create(WeightSegments);
            sphereOffsets = sphere.vertices;
            sphereIndices = sphere.triangles;
            RenderingUtility.DestroyRuntimeObject(sphere);
        }

        void OnDrawGizmosSelected()
        {
            Gizmos.matrix = transform.localToWorldMatrix;
            Gizmos.color = new Color(1f, 0.5f, 0.1f, 0.8f);
            Gizmos.DrawLine(start, end);
        }
    }
}
