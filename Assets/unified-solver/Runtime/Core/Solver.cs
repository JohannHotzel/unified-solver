using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// Scene entry point of the unified solver. Owns a <see cref="SolverCore"/> while enabled and advances it
    /// with <see cref="Time.deltaTime"/> every frame.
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

        public SolverSettings Settings => settings;

        /// <summary>The running solver, or null while the component is disabled.</summary>
        public SolverCore Core { get; private set; }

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

            if (stepRequested)
            {
                stepRequested = false;
                Core.Step();
            }
            else if (!Paused)
            {
                Core.Simulate(Time.deltaTime);
            }
        }

        void OnValidate() => settings?.Validate();
    }
}
