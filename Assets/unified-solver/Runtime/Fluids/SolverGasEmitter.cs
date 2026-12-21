using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// Emits an open plume of gas carrying smoke from a disc at this transform, along its forward (blue) axis
    /// (<see cref="GasEmitter"/>, Flex §7.2.2): the interior of the disc faster than a boundary of gas around it, smoke
    /// in the interior. Gas particles are removed after their lifetime. It follows the solver's simulated time, so a
    /// paused solver emits nothing; disabling the component removes the gas it emitted.
    /// </summary>
    [AddComponentMenu("Unified Solver/Gas Emitter")]
    public sealed class SolverGasEmitter : MonoBehaviour
    {
        [Tooltip("Solver to simulate in. Empty: the Solver on this object or a parent, else the first in the scene.")]
        [SerializeField]
        Solver solver;

        [Tooltip("The gas. Gas is forced on; the temperature is that of the emitted gas. Remove Without Smoke, on by " +
            "default, keeps the gas where the smoke is.")]
        [SerializeField]
        FluidSettings settings = PlumeSettings();

        [Tooltip("Exit speed of the interior of the plume in m/s.")]
        [SerializeField, Min(0f)]
        float interiorSpeed = 1.5f;

        [Tooltip("Exit speed of the gas around the interior in m/s. Flex emits it slower than the interior.")]
        [SerializeField, Min(0f)]
        float boundarySpeed = 1f;

        [Tooltip("Radius of the disc in metres.")]
        [SerializeField, Min(0f)]
        float radius = 0.08f;

        [Tooltip("Thickness of the gas around the smoke at the disc, in particle spacings (Flex: 1-2).")]
        [SerializeField, Range(0, 4)]
        int boundaryLayers = 2;

        [Tooltip("Seconds after which an emitted gas particle is removed. 0: never.")]
        [SerializeField, Min(0f)]
        float gasLifetime = 2.5f;

        [Tooltip("Smoke particles emitted per second. The solver's Max Diffuse Particles bounds how many live at once.")]
        [SerializeField, Min(0f)]
        float smokeRate = 30000f;

        [Tooltip("Seconds a smoke particle lives. The smoke renderer grows and fades it over this time.")]
        [SerializeField, Min(0f)]
        float smokeLifetime = 2.5f;

        [SerializeField]
        bool emitting = true;

        GasEmitter emitter;
        double lastSimulatedTime;

        /// <summary>The emitter in the solver, or null while there is none.</summary>
        public GasEmitter Emitter => emitter;

        public Solver Solver => solver;

        public bool Emitting
        {
            get => emitting;
            set => emitting = value;
        }

        public float InteriorSpeed
        {
            get => interiorSpeed;
            set => interiorSpeed = Mathf.Max(0f, value);
        }

        public float BoundarySpeed
        {
            get => boundarySpeed;
            set => boundarySpeed = Mathf.Max(0f, value);
        }

        public float Radius
        {
            get => radius;
            set => radius = Mathf.Max(0f, value);
        }

        void OnEnable()
        {
            if (solver == null)
                solver = GetComponentInParent<Solver>() ?? FindAnyObjectByType<Solver>();
            if (solver == null)
            {
                Debug.LogWarning("SolverGasEmitter found no Solver.", this);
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
            FluidSettings gas = settings;
            gas.gas = true;
            emitter = new GasEmitter(core, gas);
            lastSimulatedTime = core.Stats.SimulatedTime;
        }

        // After the solver's Update: emits what fell due in the time it simulated this frame.
        void LateUpdate()
        {
            SolverCore core = solver != null ? solver.Core : null;
            if (emitter == null || core == null)
                return;

            double now = core.Stats.SimulatedTime;
            float deltaTime = (float)(now - lastSimulatedTime);
            lastSimulatedTime = now;

            emitter.InteriorSpeed = interiorSpeed;
            emitter.BoundarySpeed = boundarySpeed;
            emitter.Radius = radius;
            emitter.BoundaryLayers = boundaryLayers;
            emitter.GasLifetime = gasLifetime;
            emitter.SmokeLifetime = smokeLifetime;
            emitter.SmokeRate = smokeRate;
            // While not emitting, time still passes for the lifetimes of the gas already out.
            Transform solverSpace = solver.transform;
            emitter.Advance(deltaTime, solverSpace.InverseTransformPoint(transform.position),
                Quaternion.Inverse(solverSpace.rotation) * transform.rotation, emitting);
        }

        void OnValidate()
        {
            settings.density = Mathf.Max(settings.density, 1e-3f);
            settings.group = Mathf.Clamp(settings.group, 0, ParticlePhase.GroupMask);
            settings.temperature = Mathf.Clamp01(settings.temperature);
            settings.gas = true;
        }

        void OnDrawGizmos()
        {
            Gizmos.color = new Color(0.75f, 0.75f, 0.8f, 0.8f);
            Gizmos.matrix = Matrix4x4.TRS(transform.position, transform.rotation, Vector3.one);
            Gizmos.DrawWireCube(Vector3.zero, new Vector3(2f * radius, 2f * radius, 0f));
            Gizmos.DrawLine(Vector3.zero, Vector3.forward * Mathf.Max(interiorSpeed * 0.25f, 0.1f));
        }

        static FluidSettings PlumeSettings()
        {
            FluidSettings plume = FluidSettings.Smoke;
            plume.removeWithoutSmoke = true;
            return plume;
        }
    }
}
