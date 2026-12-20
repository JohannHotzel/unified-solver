using System;
using System.Collections.Generic;
using UnifiedSolver.Rendering;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>Where the particles of a <see cref="SolverBody"/> come from.</summary>
    public enum BodyShapeSource
    {
        /// <summary>Solid voxelization of the mesh's distance field.</summary>
        Mesh,

        /// <summary>A box of whole particles.</summary>
        Box,

        /// <summary>A ring (torus) about the local y axis.</summary>
        Torus,
    }

    /// <summary>
    /// Simulates one or more rigid, soft or plastic bodies in a <see cref="Solver"/> through shape matching (Flex §5)
    /// and draws them with their mesh in one instanced call. The bodies start at this transform (copies on a grid
    /// in its local space) and then move on their own; the transform does not follow them. Its scale must be
    /// uniform. The bodies are created when the solver's core is, and removed when this component is disabled.
    /// </summary>
    [AddComponentMenu("Unified Solver/Body")]
    public sealed class SolverBody : MonoBehaviour
    {
        // Culling extent around the solver origin; bodies can move anywhere.
        const float FreeExtent = 100f;

        [Tooltip("Solver to simulate in. Empty: the Solver on this object or a parent, else the first in the scene.")]
        [SerializeField]
        Solver solver;

        [SerializeField]
        BodyShapeSource shape = BodyShapeSource.Mesh;

        [Tooltip("Rendered mesh, with Read/Write enabled; voxelized when the shape is Mesh. For a box or torus it " +
            "may be empty: the shape is drawn at the size of its particles.")]
        [SerializeField]
        Mesh mesh;

        [Tooltip("Signed distance field of the mesh (Assets → Unified Solver → Bake SDF). Empty: baked from the mesh " +
            "when the body is created.")]
        [SerializeField]
        SolverSdf sdf;

        [Tooltip("Size of a box shape in local space. Rounded to whole particles of diameter 2r.")]
        [SerializeField]
        Vector3 boxSize = new(0.2f, 0.2f, 0.2f);

        [Tooltip("Radius of the ring's centre line and of its tube, in local space.")]
        [SerializeField]
        Vector2 torusRadii = new(0.12f, 0.045f);

        [SerializeField]
        BodySettings settings = BodySettings.Default;

        [Tooltip("Number of bodies along the local x, y and z axes.")]
        [SerializeField]
        Vector3Int copies = Vector3Int.one;

        [Tooltip("Distance between the copies in local space.")]
        [SerializeField]
        Vector3 copySpacing = new(0.3f, 0.3f, 0.3f);

        [Tooltip("Give every copy a random orientation, the same on every run for the same seed.")]
        [SerializeField]
        bool randomRotation;

        [SerializeField]
        int seed = 1;

        [Tooltip("Initial velocity of every body in solver space, in m/s.")]
        [SerializeField]
        Vector3 velocity;

        [Tooltip("Initial angular velocity of every body in solver space, in rad/s.")]
        [SerializeField]
        Vector3 angularVelocity;

        [SerializeField]
        SolverMeshStyle style = SolverMeshStyle.Default;

        [Tooltip("Let the particle renderer draw the particles as well, for debugging the voxelization.")]
        [SerializeField]
        bool showParticles;

        readonly List<BodyInstance> instances = new();
        SolverBodyDrawer drawer;
        Mesh generatedMesh;
        SolverSdf bakedSdf;

        /// <summary>The bodies in the solver, empty while there are none.</summary>
        public IReadOnlyList<BodyInstance> Instances => instances;

        public Solver Solver => solver;

        public BodySettings Settings => settings;

        public SolverMeshStyle Style
        {
            get => style;
            set => style = value;
        }

        /// <summary>Removes the bodies and creates them again at this transform, with the current settings.</summary>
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
                Debug.LogWarning("SolverBody found no Solver.", this);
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

        void OnDestroy()
        {
            RenderingUtility.DestroyRuntimeObject(generatedMesh);
            RenderingUtility.DestroyRuntimeObject(bakedSdf);
        }

        void Create(SolverCore core)
        {
            Release();
            try
            {
                Matrix4x4 toSolver = solver.transform.worldToLocalMatrix * transform.localToWorldMatrix;
                float scale = UniformScale(toSolver);
                BodyShape bodyShape = BuildShape(core.Settings.particleRadius, scale, out Mesh renderMesh);

                var random = new System.Random(seed);
                var ids = new List<int>();
                Vector3Int count = Vector3Int.Max(copies, Vector3Int.one);
                for (int z = 0; z < count.z; z++)
                for (int y = 0; y < count.y; y++)
                for (int x = 0; x < count.x; x++)
                {
                    Vector3 offset = Vector3.Scale(new Vector3(x, y, z), copySpacing);
                    Quaternion rotation = toSolver.rotation;
                    if (randomRotation)
                        rotation *= RandomRotation(random);
                    var body = new BodyInstance(core, bodyShape, toSolver.MultiplyPoint3x4(offset), rotation, settings,
                        velocity, angularVelocity, hidden: !showParticles);
                    instances.Add(body);
                    ids.Add(body.Body);
                }

                drawer = new SolverBodyDrawer($"UnifiedSolver.Body.{name}", renderMesh, scale);
                drawer.SetBodies(ids.ToArray());
            }
            catch (Exception e) when (e is ArgumentException or InvalidOperationException)
            {
                Debug.LogError($"SolverBody '{name}' could not be created: {e.Message}", this);
                Release();
            }
        }

        BodyShape BuildShape(float particleRadius, float scale, out Mesh renderMesh)
        {
            if (shape == BodyShapeSource.Box)
            {
                BodyShape box = BodyShape.Box(boxSize * scale, particleRadius);
                renderMesh = mesh;
                if (renderMesh == null)
                {
                    // The voxelized size, whole particles per axis; the drawer scales the mesh by `scale`.
                    RenderingUtility.DestroyRuntimeObject(generatedMesh);
                    generatedMesh = BodyMeshes.Box(box.ParticleBounds.size / scale);
                    renderMesh = generatedMesh;
                }
                return box;
            }

            if (shape == BodyShapeSource.Torus)
            {
                BodyShape torus = BodyShape.Torus(torusRadii.x * scale, torusRadii.y * scale, particleRadius);
                renderMesh = mesh;
                if (renderMesh == null)
                {
                    // Drawn as the hull of its particles rather than the sampled torus, so rings that touch are drawn
                    // touching: the tube reaches the mean particle surface, depth below the torus plus r.
                    float depth = 0f;
                    foreach (Vector4 sample in torus.Sdf)
                        depth -= sample.w;
                    depth /= torus.Count;
                    float tube = torusRadii.y * scale - depth + particleRadius;
                    RenderingUtility.DestroyRuntimeObject(generatedMesh);
                    generatedMesh = BodyMeshes.Torus(torusRadii.x, tube / scale);
                    renderMesh = generatedMesh;
                }
                return torus;
            }

            if (mesh == null)
                throw new ArgumentException("a Mesh shape needs a mesh");
            renderMesh = mesh;
            SolverSdf field = sdf;
            if (field == null)
            {
                if (bakedSdf == null)
                    bakedSdf = SdfBaker.Bake(mesh);
                field = bakedSdf;
            }
            return BodyShape.FromSdf(field, particleRadius, scale);
        }

        void Release()
        {
            foreach (BodyInstance body in instances)
                body.Dispose();
            instances.Clear();
            drawer?.Dispose();
            drawer = null;
        }

        void LateUpdate()
        {
            SolverCore core = solver != null ? solver.Core : null;
            if (drawer == null || core == null)
                return;

            var solverBounds = new Bounds(Vector3.zero, Vector3.one * (2f * FreeExtent));
            Bounds world = RenderingUtility.TransformBounds(solver.transform.localToWorldMatrix, solverBounds);
            drawer.Draw(core, solver.transform, style, world, gameObject.layer);
        }

        float UniformScale(Matrix4x4 toSolver)
        {
            Vector3 s = toSolver.lossyScale;
            float min = Mathf.Min(Mathf.Abs(s.x), Mathf.Min(Mathf.Abs(s.y), Mathf.Abs(s.z)));
            float max = Mathf.Max(Mathf.Abs(s.x), Mathf.Max(Mathf.Abs(s.y), Mathf.Abs(s.z)));
            if (!(min > 0f))
                throw new ArgumentException("the body's transform has zero scale");
            if (max > 1.01f * min)
                Debug.LogWarning($"SolverBody '{name}' has a non-uniform scale {s}; using the largest axis.", this);
            return max;
        }

        // Uniformly distributed rotation (Shoemake 1992).
        static Quaternion RandomRotation(System.Random random)
        {
            double u1 = random.NextDouble(), u2 = random.NextDouble(), u3 = random.NextDouble();
            double a = Math.Sqrt(1.0 - u1), b = Math.Sqrt(u1);
            return new Quaternion((float)(a * Math.Sin(2.0 * Math.PI * u2)), (float)(a * Math.Cos(2.0 * Math.PI * u2)),
                (float)(b * Math.Sin(2.0 * Math.PI * u3)), (float)(b * Math.Cos(2.0 * Math.PI * u3)));
        }

        void OnDrawGizmosSelected()
        {
            Gizmos.color = new Color(0.3f, 0.8f, 1f, 0.8f);
            Bounds local = shape switch
            {
                BodyShapeSource.Torus => new Bounds(Vector3.zero, new Vector3(2f * (torusRadii.x + torusRadii.y),
                    2f * torusRadii.y, 2f * (torusRadii.x + torusRadii.y))),
                BodyShapeSource.Box => new Bounds(Vector3.zero, boxSize),
                _ => mesh != null ? mesh.bounds : new Bounds(Vector3.zero, boxSize),
            };
            Vector3Int count = Vector3Int.Max(copies, Vector3Int.one);
            for (int z = 0; z < count.z; z++)
            for (int y = 0; y < count.y; y++)
            for (int x = 0; x < count.x; x++)
            {
                Gizmos.matrix = transform.localToWorldMatrix *
                    Matrix4x4.Translate(Vector3.Scale(new Vector3(x, y, z), copySpacing));
                Gizmos.DrawWireCube(local.center, local.size);
            }
        }
    }
}
