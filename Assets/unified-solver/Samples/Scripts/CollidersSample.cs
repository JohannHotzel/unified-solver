using System.Collections.Generic;
using UnityEngine;
using UnityEngine.InputSystem;

namespace UnifiedSolver.Samples
{
    /// <summary>
    /// Phase 3 sample: kinematic colliders (Flex §9).
    /// - A rotating drum of 48 box colliders plus two end caps, half filled with sand: friction lifts the bed on the
    ///   rising side until it avalanches (see <see cref="RotatingDrum"/> and DrumTests).
    /// - Sand poured onto a mesh collider given as a baked signed distance field (the bunny in the scene).
    /// The drum is made of ordinary GameObjects with BoxCollider and <see cref="SolverCollider"/>, turned by this
    /// script; their motion reaches the particles through friction.
    /// R rebuilds, F toggles friction (particles and colliders), Space starts and stops the drum.
    /// </summary>
    [RequireComponent(typeof(Solver))]
    public sealed class CollidersSample : MonoBehaviour
    {
        [Header("Drum")]
        [SerializeField]
        Vector3 drumCenter = new(-1.8f, 1.5f, 0f);

        [SerializeField, Min(0.2f)]
        float drumRadius = 1.2f;

        [SerializeField, Min(0.2f)]
        float drumDepth = 0.8f;

        [Tooltip("Angular speed in rad/s about the drum axis (z).")]
        [SerializeField]
        float drumSpeed = 0.75f;

        [Tooltip("Height of the initial sand bed above the lowest point of the drum.")]
        [SerializeField, Min(0f)]
        float drumFill = 0.9f;

        [SerializeField]
        Material drumMaterial;

        [Header("Pouring")]
        [Tooltip("Centre of the spout in solver space.")]
        [SerializeField]
        Vector3 spout = new(1.6f, 2.6f, 0f);

        [SerializeField, Min(0.01f)]
        float spoutRadius = 0.2f;

        [SerializeField, Min(0f)]
        float pourSpeed = 2f;

        [Tooltip("Particles poured in total.")]
        [SerializeField, Min(0)]
        int pourBudget = 3000;

        [Header("Friction")]
        [SerializeField, Range(0f, 2f)]
        float staticFriction = 0.5f;

        [SerializeField, Range(0f, 2f)]
        float dynamicFriction = 0.4f;

        Solver solver;
        SolverCore builtFor;
        readonly List<int> particles = new();
        readonly List<Vector3> spoutLayer = new();
        Transform drum;
        float drumAngle;
        bool drumRunning = true;
        bool friction = true;
        int poured;
        float pourClock;
        double lastSimulatedTime;

        void OnEnable()
        {
            solver = GetComponent<Solver>();
            BuildDrum();
            solver.CoreCreated += Build;
            if (solver.Core != null)
                Build(solver.Core);
        }

        void OnDisable()
        {
            solver.CoreCreated -= Build;
            Clear();
            if (drum != null)
                Destroy(drum.gameObject);
            drum = null;
        }

        void Update()
        {
            if (builtFor == null || builtFor.IsDisposed)
                return;

            Keyboard keyboard = Keyboard.current;
            if (keyboard != null && keyboard.fKey.wasPressedThisFrame)
            {
                friction = !friction;
                Build(builtFor);
            }
            else if (keyboard != null && keyboard.rKey.wasPressedThisFrame)
            {
                Build(builtFor);
            }
            else if (keyboard != null && keyboard.spaceKey.wasPressedThisFrame)
            {
                drumRunning = !drumRunning;
            }

            // Drive the drum and the spout with simulated time, not frame time: when the solver drops steps (a slow
            // editor), frame time runs ahead, which would spin the drum faster than the sand sees and spawn new
            // layers into the previous ones. The pose set here is pushed with the next frame's steps.
            double simulatedTime = builtFor.Stats.SimulatedTime;
            float simulatedDelta = (float)(simulatedTime - lastSimulatedTime);
            lastSimulatedTime = simulatedTime;
            if (drumRunning)
            {
                drumAngle += drumSpeed * simulatedDelta;
                drum.SetLocalPositionAndRotation(drumCenter,
                    Quaternion.AngleAxis(drumAngle * Mathf.Rad2Deg, Vector3.forward));
            }

            Pour(simulatedDelta);
        }

        void OnGUI()
        {
            GUI.Label(new Rect(10f, Screen.height - 30f, 900f, 24f),
                $"Friction {(friction ? "on" : "off")}   Drum {(drumRunning ? "turning" : "stopped")}   " +
                $"Poured {poured}/{pourBudget}   F: toggle friction   Space: start/stop drum   R: rebuild");
        }

        // The drum is a child of the solver, so its pose is already in solver space.
        void BuildDrum()
        {
            drum = new GameObject("Drum (runtime)").transform;
            drum.SetParent(transform, false);
            drum.SetLocalPositionAndRotation(drumCenter, Quaternion.identity);

            Vector3 wallHalfExtents = RotatingDrum.WallHalfExtents(drumRadius, drumDepth);
            for (int i = 0; i < RotatingDrum.WallCount; i++)
            {
                RotatingDrum.WallPose(i, drumRadius, out Vector3 position, out Quaternion rotation);
                AddWall($"Wall {i}", position, rotation, wallHalfExtents, visible: true);
            }

            // The caps collide as square boxes but are not drawn; a disk behind the drum shows the far end, and the
            // near end stays open to the camera.
            Vector3 capHalfExtents = RotatingDrum.CapHalfExtents(drumRadius);
            for (int side = 0; side < 2; side++)
            {
                RotatingDrum.CapPose(side, drumDepth, out Vector3 position);
                AddWall(side == 0 ? "Front cap" : "Back cap", position, Quaternion.identity, capHalfExtents,
                    visible: false);
            }

            GameObject disk = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            disk.name = "Back cap (visual)";
            Destroy(disk.GetComponent<Collider>());
            disk.transform.SetParent(drum, false);
            RotatingDrum.CapPose(1, drumDepth, out Vector3 backCap);
            float diameter = 2f * (drumRadius + 2f * RotatingDrum.WallHalfThickness);
            disk.transform.SetLocalPositionAndRotation(backCap, Quaternion.Euler(90f, 0f, 0f));
            disk.transform.localScale = new Vector3(diameter, RotatingDrum.WallHalfThickness, diameter);
            if (drumMaterial != null)
                disk.GetComponent<MeshRenderer>().sharedMaterial = drumMaterial;
        }

        void AddWall(string wallName, Vector3 position, Quaternion rotation, Vector3 halfExtents, bool visible)
        {
            GameObject wall = GameObject.CreatePrimitive(PrimitiveType.Cube);
            wall.name = wallName;
            wall.transform.SetParent(drum, false);
            wall.transform.SetLocalPositionAndRotation(position, rotation);
            wall.transform.localScale = 2f * halfExtents;
            var renderer = wall.GetComponent<MeshRenderer>();
            renderer.enabled = visible;
            if (drumMaterial != null)
                renderer.sharedMaterial = drumMaterial;
            wall.AddComponent<SolverCollider>();
        }

        void Build(SolverCore core)
        {
            Clear();
            builtFor = core;
            core.Settings.staticFriction = friction ? staticFriction : 0f;
            core.Settings.dynamicFriction = friction ? dynamicFriction : 0f;
            foreach (SolverCollider c in FindObjectsByType<SolverCollider>(FindObjectsSortMode.None))
            {
                c.StaticFriction = friction ? staticFriction : 0f;
                c.DynamicFriction = friction ? dynamicFriction : 0f;
            }

            // The bed fills the bottom of the drum whatever its angle: the particles keep 1.2 r from a circle inside
            // the wall polygon, so they never start inside a wall.
            float r = core.Settings.particleRadius;
            List<Vector3> positions = RotatingDrum.Positions(r, drumCenter, drumRadius, drumDepth, drumFill, seed: 1);
            Spawn(core, positions, Vector3.zero, group: 0);

            poured = 0;
            pourClock = 0f;
            lastSimulatedTime = core.Stats.SimulatedTime;
            spoutLayer.Clear();
            float spacing = 2.1f * r;
            int extent = Mathf.FloorToInt(spoutRadius / spacing);
            for (int iz = -extent; iz <= extent; iz++)
            for (int ix = -extent; ix <= extent; ix++)
            {
                var offset = new Vector3(ix * spacing, 0f, iz * spacing);
                if (offset.magnitude <= spoutRadius)
                    spoutLayer.Add(offset);
            }
        }

        // Emits one layer of the spout whenever the previous layer has fallen one particle spacing.
        void Pour(float deltaTime)
        {
            if (poured >= pourBudget || spoutLayer.Count == 0)
                return;

            float interval = 2.1f * builtFor.Settings.particleRadius / Mathf.Max(pourSpeed, 0.1f);
            pourClock += deltaTime;
            if (pourClock < interval)
                return;
            pourClock = Mathf.Min(pourClock - interval, interval);

            int count = Mathf.Min(spoutLayer.Count, pourBudget - poured);
            var positions = new List<Vector3>(count);
            for (int i = 0; i < count; i++)
                positions.Add(spout + spoutLayer[i]);
            if (Spawn(builtFor, positions, new Vector3(0f, -pourSpeed, 0f), group: 1))
                poured += count;
        }

        bool Spawn(SolverCore core, List<Vector3> positions, Vector3 velocity, int group)
        {
            var slots = new int[positions.Count];
            if (!core.TryAllocateParticles(slots))
            {
                Debug.LogWarning("Not enough particles left in the solver.", this);
                poured = pourBudget;
                return false;
            }

            int phase = ParticlePhase.Make(group, ParticlePhase.SelfCollide);
            var states = new ParticleState[positions.Count];
            for (int i = 0; i < states.Length; i++)
                states[i] = new ParticleState(positions[i], 1f, phase) { velocity = velocity };
            core.WriteParticles(slots, states);
            particles.AddRange(slots);
            return true;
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
