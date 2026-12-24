using UnityEngine;

namespace UnifiedSolver.Diagnostics
{
    /// <summary>
    /// Small IMGUI overlay with solver statistics and the most important parameters. F1 toggles it.
    /// </summary>
    [AddComponentMenu("Unified Solver/Solver Debug HUD")]
    public sealed class SolverDebugHUD : MonoBehaviour
    {
        const float LabelWidth = 90f;

        [Tooltip("Solver to show. If empty, the first solver in the scene is used.")]
        [SerializeField]
        Solver solver;

        [SerializeField]
        bool visible = true;

        [SerializeField]
        Rect windowRect = new(10f, 10f, 280f, 0f);

        float frameSeconds;   // frame time, smoothed over about 20 frames

        /// <summary>Whether a point in screen coordinates (origin at the bottom left) lies on the open window.</summary>
        public bool Contains(Vector2 screenPoint) =>
            visible && windowRect.Contains(new Vector2(screenPoint.x, Screen.height - screenPoint.y));

        void Reset() => solver = GetComponent<Solver>();

        void Update()
        {
            float dt = Time.unscaledDeltaTime;
            frameSeconds = frameSeconds > 0f ? Mathf.Lerp(frameSeconds, dt, 0.05f) : dt;
        }

        void Awake()
        {
            if (solver == null)
                solver = FindAnyObjectByType<Solver>();
        }

        void OnGUI()
        {
            Event e = Event.current;
            if (e.type == EventType.KeyDown && e.keyCode == KeyCode.F1)
            {
                visible = !visible;
                e.Use();
            }

            if (visible && solver != null)
                windowRect = GUILayout.Window(GetInstanceID(), windowRect, DrawWindow, "Unified Solver");
        }

        void DrawWindow(int id)
        {
            if (solver.Core is { } core)
            {
                SolverStats stats = core.Stats;
                Row("Particles", $"{core.ParticleCount} / {core.ParticleCapacity}");
                Row("Constraints", $"{core.DistanceConstraintCount} distance");
                Row("Steps/frame", $"{stats.StepsLastFrame}  (dropped {stats.DroppedSteps})");
                Row("Sim time", $"{stats.SimulatedTime:F2} s");
                Row("Frame", frameSeconds > 0f ? $"{frameSeconds * 1000f:F1} ms ({1f / frameSeconds:F0} fps)" : "n/a");
                Row("CPU", $"{stats.CpuMilliseconds:F3} ms");
                Row("GPU", float.IsNaN(stats.GpuMilliseconds) ? "n/a" : $"{stats.GpuMilliseconds:F3} ms");
            }
            else
            {
                GUILayout.Label("Solver is not running.");
            }

            GUILayout.Space(6f);
            SolverSettings settings = solver.Settings;
            settings.substeps = Mathf.RoundToInt(Slider("Substeps", settings.substeps, 1, 64, "0"));
            settings.iterations = Mathf.RoundToInt(Slider("Iterations", settings.iterations, 1, 8, "0"));
            settings.relaxation = Slider("SOR ω", settings.relaxation,
                SolverSettings.MinRelaxation, SolverSettings.MaxRelaxation, "0.00");

            GUILayout.BeginHorizontal();
            solver.Paused = GUILayout.Toggle(solver.Paused, "Pause", GUI.skin.button);
            if (GUILayout.Button("Step"))
                solver.RequestStep();
            GUILayout.EndHorizontal();

            GUI.DragWindow();
        }

        static void Row(string label, string value)
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label(label, GUILayout.Width(LabelWidth));
            GUILayout.Label(value);
            GUILayout.EndHorizontal();
        }

        static float Slider(string label, float value, float min, float max, string format)
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label(label, GUILayout.Width(LabelWidth));
            GUILayout.Label(value.ToString(format), GUILayout.Width(36f));
            value = GUILayout.HorizontalSlider(value, min, max);
            GUILayout.EndHorizontal();
            return value;
        }
    }
}
