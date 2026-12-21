using System.Collections.Generic;
using UnityEngine;
using UnityEngine.InputSystem;

namespace UnifiedSolver.Samples
{
    /// <summary>
    /// Phase 6 sample: fluids (Position Based Fluids, Flex §7), built from <see cref="SolverFluid"/>,
    /// <see cref="SolverFluidEmitter"/>, <see cref="SolverFluidDrain"/>, <see cref="SolverBody"/> and
    /// <see cref="SolverCloth"/> components in the scene.
    /// - A tank of water with a ball of water dropped into it, and boxes of different densities that float or sink
    ///   (Flex Fig. 12).
    /// - An emitter pouring a stream into a sink, where a drain removes it.
    /// - A water balloon (Flex Fig. 18): cloth filled with fluid, hanging from its knot over a basin. A few seconds
    ///   after the start, or on T, its bottom is pulled down until the cloth tears and the water pours out. The pull
    ///   stops after 0.2 m (the first edge tears after about 0.1 m) and lets go 2 s later: a kinematic pull is
    ///   infinitely strong, and edges it overstretches while the tear runs (one edge per step) would snap back if it
    ///   let go at once. The pull is checked once per frame, so it can run up to one frame's steps longer.
    /// The tank and the balloon live in two solvers with the configurations of the tests: the tank at 240 steps per
    /// second with 10 iterations (Position Based Fluids), the balloon at 3 substeps of 12 iterations per 1/60 s
    /// (Flex Table 1). T tears the balloon, R rebuilds everything. The water is drawn as a surface; P (a
    /// <see cref="FluidViewToggle"/> in the scene) shows the particles instead.
    /// </summary>
    public sealed class FluidsSample : MonoBehaviour
    {
        [SerializeField]
        Solver[] solvers;

        [SerializeField]
        SolverCloth balloon;

        [Tooltip("Simulated seconds after the start at which the balloon is pulled open. 0: only on T.")]
        [SerializeField, Min(0f)]
        float tearAfter = 4f;

        [Tooltip("Speed in m/s at which the bottom of the balloon is pulled down.")]
        [SerializeField, Min(0f)]
        float pullSpeed = 1f;

        [Tooltip("Distance in metres over which it is pulled. The first edge tears after about 0.1 m; pulling on " +
            "opens the tear, and much farther it would also tear the balloon apart (and splash the water about).")]
        [SerializeField, Min(0f)]
        float pullDistance = 0.2f;

        [Tooltip("Seconds after the pull stopped at which the pulled cloth is let go.")]
        [SerializeField, Min(0f)]
        float releaseAfter = 2f;

        [Tooltip("Cloth within this distance of the balloon's lowest point is pulled.")]
        [SerializeField, Min(0f)]
        float pullRadius = 0.1f;

        enum PullState
        {
            Waiting,
            Pulling,
            Holding,
            Released,
        }

        SolverCore balloonCore;    // core the pull state below belongs to
        PullState pull;
        double pullStart;
        double stopTime;           // when the pull stopped
        int[] pulledSlots;
        float[] pulledInverseMasses;

        void Update()
        {
            Keyboard keyboard = Keyboard.current;
            if (keyboard != null && keyboard.rKey.wasPressedThisFrame)
                Rebuild();

            SolverCore core = balloon != null && balloon.Solver != null ? balloon.Solver.Core : null;
            if (core != balloonCore)
            {
                // A new core (rebuilt or re-enabled) starts with an intact balloon.
                balloonCore = core;
                pull = PullState.Waiting;
            }
            if (core == null || balloon.Instance == null)
                return;

            double now = core.Stats.SimulatedTime;
            switch (pull)
            {
                case PullState.Waiting:
                    if ((tearAfter > 0f && now >= tearAfter) || (keyboard != null && keyboard.tKey.wasPressedThisFrame))
                        StartPull(core, balloon.Instance);
                    break;
                case PullState.Pulling:
                    if (pullSpeed <= 0f || now - pullStart >= pullDistance / pullSpeed)
                        SetPulled(core, PullState.Holding);
                    break;
                case PullState.Holding:
                    if (now >= stopTime + releaseAfter)
                        SetPulled(core, PullState.Released);
                    break;
            }
        }

        /// <summary>Recreates the solvers; their components rebuild at their transforms.</summary>
        public void Rebuild()
        {
            foreach (Solver solver in solvers)
            {
                if (solver == null)
                    continue;
                solver.enabled = false;
                solver.enabled = true;
            }
        }

        /// <summary>Starts pulling the bottom of the balloon down, unless it was pulled already.</summary>
        public void TearBalloon()
        {
            SolverCore core = balloon != null && balloon.Solver != null ? balloon.Solver.Core : null;
            if (core != null && balloon.Instance != null && pull == PullState.Waiting)
                StartPull(core, balloon.Instance);
        }

        // Makes the cloth near the lowest point kinematic, moving down at the pull speed: kinematic particles keep
        // their velocity, so they move on their own. Reads the particles back once, synchronously.
        void StartPull(SolverCore core, ClothInstance cloth)
        {
            pull = PullState.Pulling;
            pullStart = core.Stats.SimulatedTime;

            var states = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(states);
            int lowest = cloth.Slots[0];
            foreach (int slot in cloth.Slots)
            {
                if (states[slot].position.y < states[lowest].position.y)
                    lowest = slot;
            }

            var slots = new List<int>();
            foreach (int slot in cloth.Slots)
            {
                if (states[slot].inverseMass > 0f &&
                    Vector3.Distance(states[slot].position, states[lowest].position) <= pullRadius)
                    slots.Add(slot);
            }
            pulledSlots = slots.ToArray();
            pulledInverseMasses = new float[pulledSlots.Length];
            var pulled = new ParticleState[pulledSlots.Length];
            for (int i = 0; i < pulledSlots.Length; i++)
            {
                ParticleState s = states[pulledSlots[i]];
                pulledInverseMasses[i] = s.inverseMass;
                s.inverseMass = 0f;
                s.velocity = Vector3.down * pullSpeed;
                pulled[i] = s;
            }
            core.WriteParticles(pulledSlots, pulled);
        }

        // Stops the pulled cloth where it is (Holding), or also gives it its mass back (Released).
        void SetPulled(SolverCore core, PullState next)
        {
            pull = next;
            if (next == PullState.Holding)
                stopTime = core.Stats.SimulatedTime;
            var states = new ParticleState[pulledSlots.Length];
            for (int i = 0; i < pulledSlots.Length; i++)
            {
                states[i] = core.ReadParticle(pulledSlots[i]);
                states[i].velocity = Vector3.zero;
                if (next == PullState.Released)
                    states[i].inverseMass = pulledInverseMasses[i];
            }
            core.WriteParticles(pulledSlots, states);
        }

        void OnGUI()
        {
            GUI.Label(new Rect(10f, Screen.height - 30f, 600f, 24f),
                "T: tear the balloon    R: rebuild    P: particles / surface");
        }
    }
}
