using System.Collections.Generic;
using UnityEngine;
using UnityEngine.InputSystem;

namespace UnifiedSolver.Samples
{
    /// <summary>
    /// Phase 1 sample: chains of particles connected by distance constraints.
    /// - A row of chains, pinned at one end and released horizontally, with compliance growing from inextensible
    ///   to very soft (XPBD).
    /// - One chain hangs from a kinematic particle that is driven on a circle (attachment through inverse mass 0).
    /// - One loose rope falls onto the ground plane.
    /// R rebuilds the scene.
    /// </summary>
    [RequireComponent(typeof(Solver))]
    public sealed class ChainsSample : MonoBehaviour
    {
        [SerializeField, Range(2, 200)]
        int linksPerChain = 20;

        [Tooltip("Distance between neighbouring particles. Twice the particle radius makes the spheres touch.")]
        [SerializeField, Min(0.001f)]
        float linkLength = 0.1f;

        // A hanging chain of n unit masses stretches by α g n (n - 1) / 2 in total, so keep α small for long chains.
        [Tooltip("Compliance of each pinned chain in m/N, from left to right.")]
        [SerializeField]
        float[] compliances = { 0f, 2e-5f, 1e-4f, 2e-4f, 4e-4f };

        [Tooltip("Damping β of the compliant chains in N·s/m (XPBD Eq. 26).")]
        [SerializeField, Min(0f)]
        float damping = 1f;

        [SerializeField]
        float anchorHeight = 3f;

        [SerializeField]
        float driverRadius = 0.6f;

        [SerializeField]
        float driverFrequency = 0.4f;

        Solver solver;
        SolverCore builtFor;
        readonly List<int> particles = new();
        readonly List<int> constraints = new();
        int driverSlot = -1;
        Vector3 driverCenter;
        float driverTime;

        void OnEnable()
        {
            solver = GetComponent<Solver>();
            solver.CoreCreated += Build;
            if (solver.Core != null)
                Build(solver.Core);
        }

        void OnDisable()
        {
            solver.CoreCreated -= Build;
            Clear();
        }

        void Update()
        {
            if (builtFor == null || builtFor.IsDisposed)
                return;

            if (Keyboard.current != null && Keyboard.current.rKey.wasPressedThisFrame)
            {
                Build(builtFor);
                return;
            }

            DriveAnchor(Time.deltaTime);
        }

        void Build(SolverCore core)
        {
            Clear();
            builtFor = core;
            driverTime = 0f;

            float spacing = 0.8f;
            float z0 = -spacing * compliances.Length * 0.5f;
            for (int i = 0; i < compliances.Length; i++)
            {
                var anchor = new Vector3(-1.5f, anchorHeight, z0 + i * spacing);
                float compliance = compliances[i];
                AddChain(core, anchor, Vector3.right, linksPerChain, compliance, compliance > 0f ? damping : 0f,
                    pinned: true, group: i);
            }

            // Hangs straight down from a kinematic particle that DriveAnchor moves on a circle.
            driverCenter = new Vector3(2.5f, anchorHeight, 0f);
            int first = AddChain(core, driverCenter + DriverOffset(0f), Vector3.down, linksPerChain / 2, 0f, 0f,
                pinned: true, group: compliances.Length);
            driverSlot = first >= 0 ? particles[first] : -1;

            // A loose rope that drops onto the ground.
            AddChain(core, new Vector3(-1.5f, anchorHeight + 1.5f, z0 - 1.5f), Vector3.right, linksPerChain, 0f, 0f,
                pinned: false, group: compliances.Length + 1);
        }

        // Adds a straight chain and returns the index of its first particle in the particles list, or -1 if the
        // solver has no room for it.
        int AddChain(SolverCore core, Vector3 start, Vector3 direction, int count, float compliance, float beta,
            bool pinned, int group)
        {
            var slots = new int[count];
            if (!core.TryAllocateParticles(slots))
            {
                Debug.LogWarning("Not enough particles left in the solver for this chain.", this);
                return -1;
            }

            int phase = ParticlePhase.Make(group);
            var states = new ParticleState[count];
            for (int i = 0; i < count; i++)
            {
                float inverseMass = pinned && i == 0 ? 0f : 1f;
                states[i] = new ParticleState(start + direction * (i * linkLength), inverseMass, phase);
            }
            core.WriteParticles(slots, states);

            var links = new DistanceConstraint[count - 1];
            for (int i = 0; i < links.Length; i++)
                links[i] = new DistanceConstraint(slots[i], slots[i + 1], linkLength, compliance, beta);
            var ids = new int[links.Length];
            core.AddDistanceConstraints(links, ids);

            int first = particles.Count;
            particles.AddRange(slots);
            constraints.AddRange(ids);
            return first;
        }

        void DriveAnchor(float deltaTime)
        {
            if (driverSlot < 0 || solver.Paused)
                return;

            driverTime += deltaTime;
            float omega = 2f * Mathf.PI * driverFrequency;
            var state = new ParticleState(driverCenter + DriverOffset(driverTime), 0f,
                ParticlePhase.Make(compliances.Length))
            {
                velocity = driverRadius * omega *
                    new Vector3(-Mathf.Sin(omega * driverTime), 0f, Mathf.Cos(omega * driverTime)),
            };
            builtFor.WriteParticles(new[] { driverSlot }, new[] { state });
        }

        Vector3 DriverOffset(float time)
        {
            float angle = 2f * Mathf.PI * driverFrequency * time;
            return driverRadius * new Vector3(Mathf.Cos(angle), 0f, Mathf.Sin(angle));
        }

        void Clear()
        {
            if (builtFor != null && !builtFor.IsDisposed)
            {
                builtFor.RemoveDistanceConstraints(constraints.ToArray());
                builtFor.FreeParticles(particles.ToArray());
            }

            particles.Clear();
            constraints.Clear();
            driverSlot = -1;
            builtFor = null;
        }
    }
}
