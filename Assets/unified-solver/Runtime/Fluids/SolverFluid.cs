using System;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// A body of fluid in a <see cref="Solver"/>: when the solver's core is created, a box, a ball or the inside of a
    /// baked distance field at this transform is filled with fluid particles on the lattice of spacing 2r (Flex §7).
    /// The particles then move on their own: moving this transform does not move them, and drains remove them
    /// (<see cref="SolverFluidDrain"/>). Disabling the component removes what is left; <see cref="Rebuild"/> fills
    /// the shape again.
    /// </summary>
    [AddComponentMenu("Unified Solver/Fluid")]
    public sealed class SolverFluid : MonoBehaviour
    {
        public enum ShapeSource
        {
            Box,
            Sphere,
            Sdf,
        }

        [Tooltip("Solver to simulate in. Empty: the Solver on this object or a parent, else the first in the scene.")]
        [SerializeField]
        Solver solver;

        [SerializeField]
        ShapeSource shape = ShapeSource.Box;

        [Tooltip("Size of the box in metres along this transform's axes, scaled by it.")]
        [SerializeField]
        Vector3 size = Vector3.one;

        [Tooltip("Radius of the ball in metres, scaled by the largest scale of this transform.")]
        [SerializeField, Min(0f)]
        float radius = 0.5f;

        [Tooltip("Distance field whose inside is filled, for the Sdf source; scaled uniformly by the largest scale " +
            "of this transform. Bake one with Assets → Unified Solver → Bake SDF.")]
        [SerializeField]
        SolverSdf sdf;

        [SerializeField]
        FluidSettings settings = FluidSettings.Default;

        [Tooltip("Initial velocity in m/s, in world space.")]
        [SerializeField]
        Vector3 velocity;

        FluidInstance instance;

        /// <summary>The particles of this fluid that are still in the solver, or null while there are none.</summary>
        public FluidInstance Instance => instance;

        public Solver Solver => solver;

        public FluidSettings Settings => settings;

        /// <summary>Removes the fluid and fills the shape again, with the current settings.</summary>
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
                Debug.LogWarning("SolverFluid found no Solver.", this);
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
            try
            {
                Vector3[] positions = Positions(core.Settings.particleRadius);
                instance = new FluidInstance(core, settings);
                if (!instance.Add(positions, solver.transform.InverseTransformVector(velocity)))
                {
                    Debug.LogWarning($"SolverFluid '{name}': the solver has no room for {positions.Length} more " +
                        "particles; raise Max Particles.", this);
                }
            }
            catch (Exception e) when (e is ArgumentException or InvalidOperationException)
            {
                Debug.LogError($"SolverFluid '{name}' could not be created: {e.Message}", this);
                Release();
            }
        }

        void Release()
        {
            instance?.Dispose();
            instance = null;
        }

        Vector3[] Positions(float particleRadius)
        {
            Transform solverSpace = solver.transform;
            Vector3 center = solverSpace.InverseTransformPoint(transform.position);
            Quaternion rotation = Quaternion.Inverse(solverSpace.rotation) * transform.rotation;
            Vector3 scale = Abs(transform.lossyScale);
            switch (shape)
            {
                case ShapeSource.Sphere:
                    return FluidShapes.Sphere(center, radius * MaxComponent(scale), particleRadius);
                case ShapeSource.Sdf:
                    if (sdf == null)
                        throw new ArgumentException("the Sdf source has no SDF asset");
                    return FluidShapes.FromSdf(sdf, center, rotation, MaxComponent(scale), particleRadius);
                default:
                    return FluidShapes.Box(center, rotation, Vector3.Scale(size, scale), particleRadius);
            }
        }

        void OnValidate()
        {
            settings.density = Mathf.Max(settings.density, 1e-3f);
            settings.group = Mathf.Clamp(settings.group, 0, ParticlePhase.GroupMask);
        }

        void OnDrawGizmosSelected()
        {
            Gizmos.color = new Color(0.2f, 0.55f, 1f, 0.8f);
            Vector3 scale = Abs(transform.lossyScale);
            switch (shape)
            {
                case ShapeSource.Sphere:
                    Gizmos.DrawWireSphere(transform.position, radius * MaxComponent(scale));
                    break;
                case ShapeSource.Box:
                    Gizmos.matrix = Matrix4x4.TRS(transform.position, transform.rotation, scale);
                    Gizmos.DrawWireCube(Vector3.zero, size);
                    break;
            }
        }

        static Vector3 Abs(Vector3 v) => new(Mathf.Abs(v.x), Mathf.Abs(v.y), Mathf.Abs(v.z));

        static float MaxComponent(Vector3 v) => Mathf.Max(v.x, Mathf.Max(v.y, v.z));
    }
}
