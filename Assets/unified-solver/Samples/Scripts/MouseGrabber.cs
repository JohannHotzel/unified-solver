using UnifiedSolver.Diagnostics;
using UnityEngine;
using UnityEngine.InputSystem;

namespace UnifiedSolver.Samples
{
    /// <summary>
    /// Drags what is simulated in a <see cref="Solver"/> with the left mouse button (<see cref="SolverCore.Grab"/>):
    /// rigid and soft bodies, cloth, ropes, and handfuls of sand or water. What is held moves in the plane through the
    /// point where it was picked up, parallel to the screen; the scroll wheel pushes it away or pulls it closer.
    /// </summary>
    // Before the solver's Update, so the steps of this frame already see the new target.
    [DefaultExecutionOrder(-50)]
    public sealed class MouseGrabber : MonoBehaviour
    {
        const float MinDepth = 0.3f;

        [SerializeField]
        Solver solver;

        [Tooltip("Empty: the main camera.")]
        [SerializeField]
        Camera view;

        [Tooltip("Its zoom is switched off while something is held, because the scroll wheel then moves that. Optional.")]
        [SerializeField]
        EditorLikeCameraController cameraController;

        [Tooltip("Clicks on this window grab nothing. Optional.")]
        [SerializeField]
        SolverDebugHUD hud;

        [SerializeField]
        GrabSettings settings = GrabSettings.Default;

        [Tooltip("Factor on the distance to the camera per unit of scrolling (a notch of most wheels is 1).")]
        [SerializeField, Range(0f, 1f)]
        float scrollSpeed = 0.05f;

        [Tooltip("What is held is not dragged below this height above the solver's ground, in m.")]
        [SerializeField, Min(0f)]
        float minHeight = 0.05f;

        SolverCore holding;    // core in which this component holds something
        float depth;           // of the held point, along the camera's forward axis
        Vector3 grip;          // held point minus the point under the pointer, in world space

        /// <summary>Whether something is held.</summary>
        public bool IsHolding => holding != null && !holding.IsDisposed && holding.IsGrabbing;

        void OnDisable() => Release();

        void OnValidate() => settings.Validate();

        void Update()
        {
            Mouse mouse = Mouse.current;
            Camera cam = view != null ? view : Camera.main;
            if (mouse == null || cam == null || solver == null)
                return;

            Vector2 pointer = mouse.position.ReadValue();
            if (mouse.leftButton.wasPressedThisFrame && cam.pixelRect.Contains(pointer) &&
                (hud == null || !hud.Contains(pointer)))
                TryGrab(cam, pointer);
            else if (!mouse.leftButton.isPressed)
                Release();

            if (IsHolding)
                Drag(cam, pointer, mouse.scroll.ReadValue().y);
            if (cameraController != null)
                cameraController.ZoomEnabled = !IsHolding;
        }

        /// <summary>Picks up what is under a point of the screen. Returns false if there is nothing.</summary>
        public bool TryGrab(Camera cam, Vector2 pointer)
        {
            Release();
            SolverCore core = solver.Core;
            if (core == null)
                return false;

            Ray world = cam.ScreenPointToRay(pointer);
            Transform space = solver.transform;
            var ray = new Ray(space.InverseTransformPoint(world.origin), space.InverseTransformDirection(world.direction));
            if (!core.TryPickParticle(ray, out int slot, out _))
                return false;

            Vector3 point = space.TransformPoint(core.Grab(slot, settings));
            holding = core;
            depth = Vector3.Dot(point - cam.transform.position, cam.transform.forward);
            grip = point - AtDepth(cam, pointer);
            return true;
        }

        /// <summary>Moves the target of what is held under a point of the screen.</summary>
        public void Drag(Camera cam, Vector2 pointer, float scroll)
        {
            depth = Mathf.Max(MinDepth, depth * Mathf.Exp(Mathf.Clamp(scroll, -10f, 10f) * scrollSpeed));
            Vector3 target = solver.transform.InverseTransformPoint(AtDepth(cam, pointer) + grip);
            if (solver.Settings.groundPlane)
                target.y = Mathf.Max(target.y, minHeight);
            holding.GrabTarget = target;
        }

        public void Release()
        {
            if (IsHolding)
                holding.ReleaseGrab();
            holding = null;
            if (cameraController != null)
                cameraController.ZoomEnabled = true;
        }

        Vector3 AtDepth(Camera cam, Vector2 pointer) => cam.ScreenToWorldPoint(new Vector3(pointer.x, pointer.y, depth));
    }
}
