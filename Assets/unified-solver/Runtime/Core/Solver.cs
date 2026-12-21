using System;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// Scene entry point of the unified solver. Owns a <see cref="SolverCore"/> while enabled and advances it
    /// with <see cref="Time.deltaTime"/> every frame. Particles live in the space of this transform.
    /// </summary>
    [DisallowMultipleComponent]
    [AddComponentMenu("Unified Solver/Solver")]
    public sealed class Solver : MonoBehaviour
    {
        [SerializeField]
        SolverSettings settings = new();

        [Tooltip("Advance the simulation in Update. Disable to drive Core.Simulate or Core.Step from your own code.")]
        [SerializeField]
        bool autoSimulate = true;

        bool stepRequested;
        SolverColliderShape[] shapes = new SolverColliderShape[16];
        SolverDrainShape[] drains = new SolverDrainShape[4];
        int pushedDrains;
        SolverGasHeaterShape[] heaters = new SolverGasHeaterShape[4];
        int pushedHeaters;

        public SolverSettings Settings => settings;

        /// <summary>The running solver, or null while the component is disabled.</summary>
        public SolverCore Core { get; private set; }

        /// <summary>
        /// Raised after a new <see cref="Core"/> was created. A core starts empty, so anything that owns particles
        /// re-creates them here.
        /// </summary>
        public event Action<SolverCore> CoreCreated;

        public bool AutoSimulate
        {
            get => autoSimulate;
            set => autoSimulate = value;
        }

        /// <summary>Stops time from advancing. <see cref="RequestStep"/> still works while paused.</summary>
        public bool Paused { get; set; }

        /// <summary>Runs exactly one step in the next Update (requires <see cref="AutoSimulate"/>).</summary>
        public void RequestStep() => stepRequested = true;

        void OnEnable()
        {
            if (!SystemInfo.supportsComputeShaders)
            {
                Debug.LogError("Unified Solver needs compute shader support (Metal, DirectX 11+ or Vulkan).", this);
                enabled = false;
                return;
            }

            Core = new SolverCore(settings);
            pushedDrains = 0;
            pushedHeaters = 0;
            CoreCreated?.Invoke(Core);
        }

        void OnDisable()
        {
            Core?.Dispose();
            Core = null;
        }

        void Update()
        {
            if (Core == null || !autoSimulate)
                return;

            PushColliders();
            PushDrains();
            PushHeaters();

            if (stepRequested)
            {
                stepRequested = false;
                Core.Step();
            }
            else
            {
                // While paused, Simulate(0) still uploads particle and constraint changes so they show up.
                Core.Simulate(Paused ? 0f : Time.deltaTime);
            }
        }

        // Hands the current pose of every enabled SolverCollider to the core, in the space of this transform.
        void PushColliders()
        {
            var active = SolverCollider.Active;
            if (shapes.Length < active.Count)
                shapes = new SolverColliderShape[Mathf.NextPowerOfTwo(active.Count)];

            int count = 0;
            foreach (SolverCollider c in active)
            {
                if (c.TryGetShape(transform, out SolverColliderShape shape))
                    shapes[count++] = shape;
            }
            Core.SetColliders(shapes.AsSpan(0, count));
        }

        // The same for every enabled SolverFluidDrain.
        void PushDrains()
        {
            var active = SolverFluidDrain.Active;
            if (active.Count == 0 && pushedDrains == 0)
                return;
            if (drains.Length < active.Count)
                drains = new SolverDrainShape[Mathf.NextPowerOfTwo(active.Count)];
            for (int i = 0; i < active.Count; i++)
                drains[i] = active[i].GetShape(transform);
            Core.SetDrains(drains.AsSpan(0, active.Count));
            pushedDrains = active.Count;
        }

        // The same for every enabled SolverGasHeater.
        void PushHeaters()
        {
            var active = SolverGasHeater.Active;
            if (active.Count == 0 && pushedHeaters == 0)
                return;
            if (heaters.Length < active.Count)
                heaters = new SolverGasHeaterShape[Mathf.NextPowerOfTwo(active.Count)];
            for (int i = 0; i < active.Count; i++)
                heaters[i] = active[i].GetShape(transform);
            Core.SetGasHeaters(heaters.AsSpan(0, active.Count));
            pushedHeaters = active.Count;
        }

        void OnValidate() => settings?.Validate();
    }
}
