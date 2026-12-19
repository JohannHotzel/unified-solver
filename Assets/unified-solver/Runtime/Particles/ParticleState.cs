using System.Runtime.InteropServices;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// State of one particle as it is written to and read from the solver. Positions and velocities are in
    /// solver space. The layout matches <c>ParticleState</c> in <c>SolverCommon.hlsl</c>.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct ParticleState
    {
        public Vector3 position;

        /// <summary>1 / mass. 0 makes the particle kinematic: gravity and constraints do not move it.</summary>
        public float inverseMass;

        public Vector3 velocity;

        /// <summary>Group and flags, see <see cref="ParticlePhase"/>.</summary>
        public int phase;

        public const int Stride = 32;

        public ParticleState(Vector3 position, float inverseMass, int phase = 0)
        {
            this.position = position;
            this.inverseMass = inverseMass;
            velocity = Vector3.zero;
            this.phase = phase;
        }
    }
}
