using UnityEngine;

namespace UnifiedSolver.Samples
{
    /// <summary>
    /// Moves a <see cref="SolverCollider"/> back and forth along its local x axis, like the paddle of a wave pool.
    /// It rests for <see cref="delay"/> seconds first. The position follows 1 - cos, so it starts and turns smoothly.
    /// </summary>
    public sealed class WavePaddle : MonoBehaviour
    {
        [Tooltip("Distance between the two turning points in metres.")]
        [Min(0f)]
        [SerializeField]
        float stroke = 0.25f;

        [Tooltip("Time for one stroke forth and back in seconds.")]
        [Min(0.1f)]
        [SerializeField]
        float period = 1.6f;

        [Tooltip("Seconds before the paddle starts to move.")]
        [Min(0f)]
        [SerializeField]
        float delay = 2f;

        Vector3 restPosition;
        float startTime;

        void OnEnable()
        {
            restPosition = transform.localPosition;
            startTime = Time.time + delay;
        }

        void OnDisable() => transform.localPosition = restPosition;

        void Update()
        {
            float time = Mathf.Max(0f, Time.time - startTime);
            float offset = 0.5f * stroke * (1f - Mathf.Cos(2f * Mathf.PI * time / period));
            transform.localPosition = restPosition + transform.localRotation * (offset * Vector3.right);
        }
    }
}
