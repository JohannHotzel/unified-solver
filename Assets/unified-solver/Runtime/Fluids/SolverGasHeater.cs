using System.Collections.Generic;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// A box that heats the gas inside it (<see cref="SolverCore.SetGasHeaters"/>, Flex §7.2.1) and can release smoke
    /// into it (<see cref="SmokeSource"/>): hot gas rises and carries the smoke, as from a fire or a radiator. Every
    /// <see cref="Solver"/> in the scene uses every enabled heater. The box is <see cref="Size"/> scaled by this
    /// transform; move it freely.
    /// </summary>
    [AddComponentMenu("Unified Solver/Gas Heater")]
    [DisallowMultipleComponent]
    public sealed class SolverGasHeater : MonoBehaviour
    {
        static readonly List<SolverGasHeater> active = new();

        [Tooltip("Solver whose time drives the smoke. Empty: the Solver on this object or a parent, else the first " +
            "in the scene. The heat itself goes to every solver.")]
        [SerializeField]
        Solver solver;

        [Tooltip("Size of the box in metres along this transform's axes, scaled by it.")]
        [SerializeField]
        Vector3 size = new(0.1f, 0.06f, 0.1f);

        [Tooltip("Temperature the gas inside is heated to, 0 to 1.")]
        [SerializeField, Range(0f, 1f)]
        float temperature = 1f;

        [Tooltip("Smoke particles released in the box per second. 0: none.")]
        [SerializeField, Min(0f)]
        float smokeRate = 10000f;

        [Tooltip("Seconds a smoke particle lives.")]
        [SerializeField, Min(0f)]
        float smokeLifetime = 10f;

        SmokeSource smoke;
        double lastSimulatedTime;

        internal static IReadOnlyList<SolverGasHeater> Active => active;

        public Vector3 Size
        {
            get => size;
            set => size = value;
        }

        public float Temperature
        {
            get => temperature;
            set => temperature = Mathf.Clamp01(value);
        }

        public float SmokeRate
        {
            get => smokeRate;
            set => smokeRate = Mathf.Max(0f, value);
        }

        void OnEnable()
        {
            active.Add(this);
            if (solver == null)
                solver = GetComponentInParent<Solver>() ?? FindAnyObjectByType<Solver>();
            if (solver == null)
                return;
            solver.CoreCreated += Create;
            if (solver.Core != null)
                Create(solver.Core);
        }

        void OnDisable()
        {
            active.Remove(this);
            if (solver != null)
                solver.CoreCreated -= Create;
            smoke = null;
        }

        void Create(SolverCore core)
        {
            smoke = new SmokeSource(core);
            lastSimulatedTime = core.Stats.SimulatedTime;
        }

        // After the solver's Update: releases the smoke due in the time it simulated this frame.
        void LateUpdate()
        {
            SolverCore core = solver != null ? solver.Core : null;
            if (smoke == null || core == null)
                return;
            double now = core.Stats.SimulatedTime;
            float deltaTime = (float)(now - lastSimulatedTime);
            lastSimulatedTime = now;
            smoke.Rate = smokeRate;
            smoke.Lifetime = smokeLifetime;
            SolverGasHeaterShape shape = GetShape(solver.transform);
            smoke.Advance(deltaTime, shape.center, shape.halfExtents, shape.rotation);
        }

        /// <summary>The box in the space of <paramref name="solverSpace"/>.</summary>
        internal SolverGasHeaterShape GetShape(Transform solverSpace)
        {
            Vector3 scale = transform.lossyScale;
            var halfExtents = new Vector3(Mathf.Abs(0.5f * size.x * scale.x), Mathf.Abs(0.5f * size.y * scale.y),
                Mathf.Abs(0.5f * size.z * scale.z));
            return new SolverGasHeaterShape(solverSpace.InverseTransformPoint(transform.position), halfExtents,
                Quaternion.Inverse(solverSpace.rotation) * transform.rotation, temperature);
        }

        void OnDrawGizmos()
        {
            Vector3 scale = transform.lossyScale;
            Gizmos.matrix = Matrix4x4.TRS(transform.position, transform.rotation,
                new Vector3(Mathf.Abs(scale.x), Mathf.Abs(scale.y), Mathf.Abs(scale.z)));
            Gizmos.color = new Color(1f, 0.3f, 0.1f, 0.8f);
            Gizmos.DrawWireCube(Vector3.zero, size);
        }
    }
}
