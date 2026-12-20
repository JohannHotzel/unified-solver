using System.Collections.Generic;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// A box that takes the fluid particles entering it out of the simulation (<see cref="SolverCore.SetDrains"/>),
    /// for example a plughole, or the end of an emitter's stream. Every <see cref="Solver"/> in the scene uses every
    /// enabled drain, checked once per frame. The box is <see cref="Size"/> scaled by this transform; move it
    /// freely.
    /// </summary>
    [AddComponentMenu("Unified Solver/Fluid Drain")]
    [DisallowMultipleComponent]
    public sealed class SolverFluidDrain : MonoBehaviour
    {
        static readonly List<SolverFluidDrain> active = new();

        [Tooltip("Size of the box in metres along this transform's axes, scaled by it.")]
        [SerializeField]
        Vector3 size = Vector3.one;

        internal static IReadOnlyList<SolverFluidDrain> Active => active;

        public Vector3 Size
        {
            get => size;
            set => size = value;
        }

        void OnEnable() => active.Add(this);

        void OnDisable() => active.Remove(this);

        /// <summary>The box in the space of <paramref name="solverSpace"/>.</summary>
        internal SolverDrainShape GetShape(Transform solverSpace)
        {
            Vector3 scale = transform.lossyScale;
            var halfExtents = new Vector3(Mathf.Abs(0.5f * size.x * scale.x), Mathf.Abs(0.5f * size.y * scale.y),
                Mathf.Abs(0.5f * size.z * scale.z));
            return new SolverDrainShape(solverSpace.InverseTransformPoint(transform.position), halfExtents,
                Quaternion.Inverse(solverSpace.rotation) * transform.rotation);
        }

        void OnDrawGizmos()
        {
            Vector3 scale = transform.lossyScale;
            Gizmos.matrix = Matrix4x4.TRS(transform.position, transform.rotation,
                new Vector3(Mathf.Abs(scale.x), Mathf.Abs(scale.y), Mathf.Abs(scale.z)));
            Gizmos.color = new Color(1f, 0.45f, 0.2f, 0.8f);
            Gizmos.DrawWireCube(Vector3.zero, size);
        }
    }
}
