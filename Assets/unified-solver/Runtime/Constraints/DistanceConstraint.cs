using System.Runtime.InteropServices;

namespace UnifiedSolver
{
    /// <summary>
    /// Keeps two particles at <see cref="restLength"/> (PBD §3.3). Solved with XPBD (XPBD Eq. 18) including
    /// constraint damping (XPBD Eq. 26). The layout matches <c>DistanceConstraint</c> in <c>SolverCommon.hlsl</c>.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct DistanceConstraint
    {
        public int particleA;
        public int particleB;
        public float restLength;

        /// <summary>Inverse stiffness α in m/N. 0 is inextensible.</summary>
        public float compliance;

        /// <summary>
        /// Damping coefficient β in N·s/m. XPBD damping scales with compliance (γ = αβ/Δt), so it has no effect on
        /// inextensible constraints.
        /// </summary>
        public float damping;

        public const int Stride = 20;

        public DistanceConstraint(int particleA, int particleB, float restLength, float compliance = 0f,
            float damping = 0f)
        {
            this.particleA = particleA;
            this.particleB = particleB;
            this.restLength = restLength;
            this.compliance = compliance;
            this.damping = damping;
        }
    }
}
