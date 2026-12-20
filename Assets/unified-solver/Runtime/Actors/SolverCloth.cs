using System;
using System.Collections.Generic;
using UnifiedSolver.Rendering;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>
    /// Simulates a triangle mesh as cloth in a <see cref="Solver"/> and draws it double sided, with the mesh's UVs
    /// and normals from the solver (Flex §8). Vertices inside a pin region are pinned and follow this transform.
    /// The cloth is created when the solver's core is, and removed when this component is disabled.
    /// </summary>
    [AddComponentMenu("Unified Solver/Cloth")]
    public sealed class SolverCloth : MonoBehaviour
    {
        // Culling extent around the solver origin for cloth that is not pinned, whose particles can be anywhere.
        const float FreeExtent = 100f;

        [Tooltip("Solver to simulate in. Empty: the Solver on this object or a parent, else the first in the scene.")]
        [SerializeField]
        Solver solver;

        [Tooltip("Triangle mesh with Read/Write enabled. Empty: a 1 m × 1 m grid of 20 × 20 quads in the local XZ " +
            "plane. Use a vertex spacing of about the particle diameter, so self-collision closes the surface.")]
        [SerializeField]
        Mesh mesh;

        [SerializeField]
        ClothSettings settings = ClothSettings.Default;

        [Tooltip("Vertices inside any of these boxes (in the mesh's space, i.e. local to this transform) are pinned.")]
        [SerializeField]
        List<Bounds> pinRegions = new();

        [SerializeField]
        SolverMeshStyle style = SolverMeshStyle.Default;

        ClothInstance instance;
        SolverMeshDrawer drawer;
        int[] sourceTriangles;     // index list of the source mesh, for the drawer
        bool[] sourceTorn;         // per source triangle: removed by a tear
        Mesh defaultMesh;
        Matrix4x4 meshToSolver;
        Bounds solverBounds;

        /// <summary>The cloth in the solver, or null while there is none.</summary>
        public ClothInstance Instance => instance;

        public Solver Solver => solver;

        public ClothSettings Settings => settings;

        public SolverMeshStyle Style
        {
            get => style;
            set => style = value;
        }

        /// <summary>Changes aerodynamics and pressure while running.</summary>
        public void SetAirAndPressure(float drag, float lift, float pressure, float volumeCompliance)
        {
            settings.drag = drag;
            settings.lift = lift;
            settings.pressure = pressure;
            settings.volumeCompliance = volumeCompliance;
            instance?.SetAirAndPressure(drag, lift, pressure, volumeCompliance);
        }

        /// <summary>Removes the cloth and creates it again in its rest shape, with the current settings.</summary>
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
                Debug.LogWarning("SolverCloth found no Solver.", this);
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

        void OnDestroy() => RenderingUtility.DestroyRuntimeObject(defaultMesh);

        void Create(SolverCore core)
        {
            Release();
            Mesh source = mesh;
            if (source == null)
            {
                if (defaultMesh == null)
                    defaultMesh = ClothMeshes.Grid(1f, 1f, 20, 20);
                source = defaultMesh;
            }

            try
            {
                ClothTopology topology = ClothTopology.FromMesh(source);
                meshToSolver = MeshToSolver();
                var pinned = new List<int>();
                for (int p = 0; p < topology.ParticleCount; p++)
                {
                    foreach (Bounds region in pinRegions)
                    {
                        if (region.Contains(topology.Positions[p]))
                        {
                            pinned.Add(p);
                            break;
                        }
                    }
                }
                instance = new ClothInstance(core, topology, meshToSolver, settings, pinned);

                int[] vertexToParticle = topology.VertexToParticle;
                var vertexSlots = new int[vertexToParticle.Length];
                for (int v = 0; v < vertexSlots.Length; v++)
                    vertexSlots[v] = instance.Slots[vertexToParticle[v]];
                drawer = new SolverMeshDrawer($"UnifiedSolver.Cloth.{name}", CullMode.Off);
                sourceTriangles = source.triangles;
                sourceTorn = new bool[sourceTriangles.Length / 3];
                drawer.SetCloth(vertexSlots, source.uv, sourceTriangles);
                instance.Torn += OnTorn;
                solverBounds = CullingBounds(instance, pinned.Count > 0);
            }
            catch (Exception e) when (e is ArgumentException or InvalidOperationException)
            {
                Debug.LogError($"SolverCloth '{name}' could not be created: {e.Message}", this);
                Release();
            }
        }

        // Drops the triangles of torn edges from the drawn mesh.
        void OnTorn(IReadOnlyList<int> removed)
        {
            foreach (int t in removed)
                sourceTorn[instance.Topology.TriangleSources[t]] = true;
            var indices = new List<int>(sourceTriangles.Length);
            for (int t = 0; t < sourceTorn.Length; t++)
            {
                if (sourceTorn[t])
                    continue;
                indices.Add(sourceTriangles[3 * t]);
                indices.Add(sourceTriangles[3 * t + 1]);
                indices.Add(sourceTriangles[3 * t + 2]);
            }
            drawer.SetIndices(indices.ToArray(), indices.Count);
        }

        void Release()
        {
            instance?.Dispose();
            instance = null;
            drawer?.Dispose();
            drawer = null;
        }

        void LateUpdate()
        {
            SolverCore core = solver != null ? solver.Core : null;
            if (instance == null || core == null)
                return;

            Matrix4x4 current = MeshToSolver();
            if (current != meshToSolver)
            {
                meshToSolver = current;
                instance.MovePinned(current);
            }

            drawer.UpdateCloth(core);
            Bounds world = RenderingUtility.TransformBounds(solver.transform.localToWorldMatrix, solverBounds);
            if (drawer.IndexCount > 0)
                drawer.Draw(solver.transform, style, world, gameObject.layer, 0, drawer.IndexCount);
        }

        Matrix4x4 MeshToSolver() => solver.transform.worldToLocalMatrix * transform.localToWorldMatrix;

        // A pinned cloth stays within its own size of its rest shape; a free one can fall anywhere.
        static Bounds CullingBounds(ClothInstance cloth, bool pinned)
        {
            if (!pinned)
                return new Bounds(Vector3.zero, Vector3.one * (2f * FreeExtent));
            var bounds = new Bounds(cloth.RestPositions[0], Vector3.zero);
            foreach (Vector3 p in cloth.RestPositions)
                bounds.Encapsulate(p);
            bounds.Expand(2.5f * bounds.size.magnitude);
            return bounds;
        }

        void OnDrawGizmosSelected()
        {
            Gizmos.matrix = transform.localToWorldMatrix;
            Gizmos.color = new Color(1f, 0.5f, 0.1f, 0.8f);
            foreach (Bounds region in pinRegions)
                Gizmos.DrawWireCube(region.center, region.size);
        }
    }
}
