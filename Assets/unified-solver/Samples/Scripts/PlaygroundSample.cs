using System.Collections.Generic;
using UnifiedSolver.Rendering;
using UnityEngine;
using UnityEngine.InputSystem;

namespace UnifiedSolver.Samples
{
    /// <summary>
    /// Everything at once, in one solver at steps of 0.02 s, so that all of it interacts: rigid, soft and plastic
    /// bodies, cloth, an inflated ball, ropes, sand, water with a tap and an overflow, smoke, and static colliders. All
    /// but the smoke can be dragged with the mouse (<see cref="MouseGrabber"/>). This component adds the sand, for which
    /// there is no component, and the keys: R rebuilds everything, W toggles the wind, P switches between the surface
    /// and the smoke and the particles behind them.
    /// </summary>
    public sealed class PlaygroundSample : MonoBehaviour
    {
        [SerializeField]
        Solver solver;

        [Header("Sand")]
        [Tooltip("Where the heap of sand stands; its base is at this transform.")]
        [SerializeField]
        Transform sandHeap;

        [SerializeField, Min(0.05f)]
        float sandRadius = 0.35f;

        [SerializeField, Min(0.05f)]
        float sandHeight = 0.4f;

        [Tooltip("Bulk density of the sand in kg/m³.")]
        [SerializeField, Min(1f)]
        float sandDensity = 1500f;

        [Header("Wind")]
        [Tooltip("Wind velocity in m/s while the wind is on. It moves the cloth and the smoke.")]
        [SerializeField]
        Vector3 wind = new(1f, 0f, 2.5f);

        [SerializeField]
        bool windOn;

        [Header("View")]
        [SerializeField]
        bool surface = true;

        // Group of the sand; the groups of the scene's other components are set in their settings.
        const int SandGroup = 100;

        void OnEnable()
        {
            if (solver == null)
                return;
            solver.CoreCreated += AddSand;
            if (solver.Core != null)
                AddSand(solver.Core);
            Apply();
        }

        void OnDisable()
        {
            if (solver != null)
                solver.CoreCreated -= AddSand;
        }

        void Update()
        {
            Keyboard keyboard = Keyboard.current;
            if (keyboard == null || solver == null)
                return;
            if (keyboard.rKey.wasPressedThisFrame)
                Rebuild();
            if (keyboard.wKey.wasPressedThisFrame)
            {
                windOn = !windOn;
                Apply();
            }
            if (keyboard.pKey.wasPressedThisFrame)
            {
                surface = !surface;
                Apply();
            }
        }

        /// <summary>Recreates the solver; everything in it is built again at its transform.</summary>
        public void Rebuild()
        {
            solver.enabled = false;
            solver.enabled = true;
        }

        void Apply()
        {
            solver.Settings.wind = windOn ? wind : Vector3.zero;
            if (solver.TryGetComponent(out FluidSurfaceRenderer fluid))
                fluid.enabled = surface;
            if (solver.TryGetComponent(out SmokeRenderer smoke))
                smoke.enabled = surface;
            // The particle renderer always draws the sand; bodies, cloth and ropes draw themselves.
            if (solver.TryGetComponent(out ParticleRenderer particles))
                particles.ParticleFilter = surface ? ParticleRenderer.Filter.AllButFluid : ParticleRenderer.Filter.All;
        }

        // The sand lives as long as the core, so nothing has to free it.
        void AddSand(SolverCore core)
        {
            if (sandHeap == null)
                return;
            float r = core.Settings.particleRadius;
            Vector3 center = solver.transform.InverseTransformPoint(sandHeap.position);
            List<Vector3> positions = SandCastle.Positions(r, sandRadius, sandHeight, center, 1);
            var slots = new int[positions.Count];
            if (!core.TryAllocateParticles(slots))
            {
                Debug.LogWarning("Not enough particles left in the solver for the sand.", this);
                return;
            }
            float inverseMass = 1f / (sandDensity * 8f * r * r * r);
            int phase = ParticlePhase.Make(SandGroup, ParticlePhase.SelfCollide);
            var states = new ParticleState[slots.Length];
            for (int i = 0; i < states.Length; i++)
                states[i] = new ParticleState(positions[i], inverseMass, phase);
            core.WriteParticles(slots, states);
        }

        void OnGUI()
        {
            GUI.Label(new Rect(10f, Screen.height - 50f, 900f, 40f),
                "Left mouse: drag (scroll: nearer / farther)    Right mouse: look    Middle mouse: pan    Scroll: zoom\n" +
                $"R: rebuild    W: wind {(windOn ? "on" : "off")}    P: surface / particles    F1: statistics");
        }
    }
}
