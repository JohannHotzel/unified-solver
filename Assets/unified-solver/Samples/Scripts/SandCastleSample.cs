using System.Collections.Generic;
using UnityEngine;
using UnityEngine.InputSystem;

namespace UnifiedSolver.Samples
{
    /// <summary>
    /// Phase 2 sample, Flex Fig. 11: a sand castle of self-colliding particles. With position-based friction it stays
    /// a steep pile; without friction it flows apart.
    /// R rebuilds the castle, F toggles friction and rebuilds.
    /// The scene's solver runs 20 substeps per step of 0.02 s with stack mass scaling (see SandCastleTests for why).
    /// </summary>
    [RequireComponent(typeof(Solver))]
    public sealed class SandCastleSample : MonoBehaviour
    {
        [SerializeField, Min(0.1f)]
        float castleRadius = 0.75f;

        [SerializeField, Min(0.1f)]
        float castleHeight = 1.5f;

        [SerializeField, Range(0f, 2f)]
        float staticFriction = 0.5f;

        [SerializeField, Range(0f, 2f)]
        float dynamicFriction = 0.4f;

        [SerializeField]
        int seed = 1;

        Solver solver;
        SolverCore builtFor;
        readonly List<int> particles = new();
        bool friction = true;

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
            if (builtFor == null || builtFor.IsDisposed || Keyboard.current == null)
                return;

            if (Keyboard.current.fKey.wasPressedThisFrame)
            {
                friction = !friction;
                Build(builtFor);
            }
            else if (Keyboard.current.rKey.wasPressedThisFrame)
            {
                Build(builtFor);
            }
        }

        void OnGUI()
        {
            GUI.Label(new Rect(10f, Screen.height - 30f, 600f, 24f),
                $"Friction {(friction ? "on" : "off")}   F: toggle friction   R: rebuild");
        }

        void Build(SolverCore core)
        {
            Clear();
            builtFor = core;
            core.Settings.staticFriction = friction ? staticFriction : 0f;
            core.Settings.dynamicFriction = friction ? dynamicFriction : 0f;

            float r = core.Settings.particleRadius;
            List<Vector3> positions = SandCastle.Positions(r, castleRadius, castleHeight, Vector3.zero, seed);
            var slots = new int[positions.Count];
            if (!core.TryAllocateParticles(slots))
            {
                Debug.LogWarning("Not enough particles left in the solver for the castle.", this);
                return;
            }

            int phase = ParticlePhase.Make(0, ParticlePhase.SelfCollide);
            var states = new ParticleState[positions.Count];
            for (int i = 0; i < states.Length; i++)
                states[i] = new ParticleState(positions[i], 1f, phase);
            core.WriteParticles(slots, states);
            particles.AddRange(slots);
        }

        void Clear()
        {
            if (builtFor != null && !builtFor.IsDisposed)
                builtFor.FreeParticles(particles.ToArray());
            particles.Clear();
            builtFor = null;
        }
    }
}
