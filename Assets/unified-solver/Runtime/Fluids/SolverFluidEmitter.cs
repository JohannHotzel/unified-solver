using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// Emits a stream of fluid from a disc at this transform, along its forward (blue) axis (<see cref="FluidEmitter"/>):
    /// a new layer of particles whenever the stream has advanced one particle spacing, so it leaves at rest density.
    /// It follows the solver's simulated time, so a paused solver emits nothing. Drains remove the emitted particles
    /// (<see cref="SolverFluidDrain"/>); disabling the component removes the rest.
    /// </summary>
    [AddComponentMenu("Unified Solver/Fluid Emitter")]
    public sealed class SolverFluidEmitter : MonoBehaviour
    {
        [Tooltip("Solver to simulate in. Empty: the Solver on this object or a parent, else the first in the scene.")]
        [SerializeField]
        Solver solver;

        [SerializeField]
        FluidSettings settings = FluidSettings.Default;

        [Tooltip("Exit speed of the stream in m/s.")]
        [SerializeField, Min(0f)]
        float speed = 2f;

        [Tooltip("Radius of the disc in metres.")]
        [SerializeField, Min(0f)]
        float radius = 0.1f;

        [Tooltip("Emission pauses while this many emitted particles are in the solver. 0: until the solver is full.")]
        [SerializeField, Min(0)]
        int maxParticles;

        [SerializeField]
        bool emitting = true;

        FluidEmitter emitter;
        double lastSimulatedTime;

        /// <summary>The emitter in the solver, or null while there is none.</summary>
        public FluidEmitter Emitter => emitter;

        public Solver Solver => solver;

        public bool Emitting
        {
            get => emitting;
            set => emitting = value;
        }

        public float Speed
        {
            get => speed;
            set => speed = Mathf.Max(0f, value);
        }

        public float Radius
        {
            get => radius;
            set => radius = Mathf.Max(0f, value);
        }

        public int MaxParticles
        {
            get => maxParticles;
            set => maxParticles = Mathf.Max(0, value);
        }

        void OnEnable()
        {
            if (solver == null)
                solver = GetComponentInParent<Solver>() ?? FindAnyObjectByType<Solver>();
            if (solver == null)
            {
                Debug.LogWarning("SolverFluidEmitter found no Solver.", this);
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
            emitter?.Dispose();
            emitter = null;
        }

        void Create(SolverCore core)
        {
            emitter?.Dispose();
            emitter = new FluidEmitter(core, settings);
            lastSimulatedTime = core.Stats.SimulatedTime;
        }

        // After the solver's Update: emits the layers that fell due in the time it simulated this frame.
        void LateUpdate()
        {
            SolverCore core = solver != null ? solver.Core : null;
            if (emitter == null || core == null)
                return;

            double now = core.Stats.SimulatedTime;
            float deltaTime = (float)(now - lastSimulatedTime);
            lastSimulatedTime = now;
            if (!emitting)
                return;

            emitter.Speed = speed;
            emitter.Radius = radius;
            emitter.MaxParticles = maxParticles;
            Transform solverSpace = solver.transform;
            emitter.Advance(deltaTime, solverSpace.InverseTransformPoint(transform.position),
                Quaternion.Inverse(solverSpace.rotation) * transform.rotation);
        }

        void OnValidate()
        {
            settings.density = Mathf.Max(settings.density, 1e-3f);
            settings.group = Mathf.Clamp(settings.group, 0, ParticlePhase.GroupMask);
        }

        void OnDrawGizmos()
        {
            Gizmos.color = new Color(0.2f, 0.55f, 1f, 0.8f);
            Gizmos.matrix = Matrix4x4.TRS(transform.position, transform.rotation, Vector3.one);
            Gizmos.DrawWireCube(Vector3.zero, new Vector3(2f * radius, 2f * radius, 0f));
            Gizmos.DrawLine(Vector3.zero, Vector3.forward * Mathf.Max(speed * 0.25f, 0.1f));
        }
    }
}
