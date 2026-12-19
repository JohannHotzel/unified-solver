using System;
using System.Runtime.InteropServices;

namespace UnifiedSolver
{
    [Flags]
    public enum DistanceConstraintFlags
    {
        None = 0,

        /// <summary>
        /// Unilateral: only resists stretching beyond the rest length, never compression. Used as a long range
        /// attachment ("tether", Flex §8, Kim et al. 2012) from a particle to an attachment point.
        /// </summary>
        Tether = 1,

        /// <summary>
        /// Unilateral: only resists compression below the rest length, never stretching. Used for the bending of
        /// ropes (particle i to i + 2): bending brings them closer, so a strut resists it, but it can never carry
        /// the rope's tension, not even across a link that just broke.
        /// </summary>
        Strut = 2,
    }

    /// <summary>
    /// Keeps two particles at <see cref="restLength"/> (PBD §3.3). Solved with XPBD (XPBD Eq. 18) including
    /// constraint damping (XPBD Eq. 26). A constraint with a <see cref="breakForce"/> breaks once both its force
    /// (|λ| / Δt² of a substep, XPBD §4.1) and that force averaged over about one time step exceed it. The layout
    /// matches <c>DistanceConstraint</c> in <c>SolverCommon.hlsl</c>.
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

        /// <summary>
        /// Force in N at which the constraint breaks and is removed; 0 never breaks. The overload must be sustained
        /// for about a time step: spikes shorter than that count by their share of it (see
        /// DistanceConstraints.compute).
        /// </summary>
        public float breakForce;

        public DistanceConstraintFlags flags;

        /// <summary>
        /// Breakable constraints with the same non-zero group break one at a time: after one breaks, no other of the
        /// group breaks for one time step. Give the links of a rope one group. Its tension is nearly uniform, and the
        /// solver passes the release after a break on by only a few links per substep, so without a group the links
        /// that the release has not reached yet pass their break force as well. 0: no group. Otherwise 1 + the slot
        /// of a particle that belongs to the group's owner alone, for example the rope's first particle, so groups of
        /// different owners never clash.
        /// </summary>
        public int breakGroup;

        // Set by the solver: distinguishes a reused id from the constraint that held it before (see
        // DistanceConstraintSet). Not part of the public description of a constraint.
        internal int generation;

        public const int Stride = 36;

        public DistanceConstraint(int particleA, int particleB, float restLength, float compliance = 0f,
            float damping = 0f)
        {
            this.particleA = particleA;
            this.particleB = particleB;
            this.restLength = restLength;
            this.compliance = compliance;
            this.damping = damping;
            breakForce = 0f;
            flags = DistanceConstraintFlags.None;
            breakGroup = 0;
            generation = 0;
        }

        /// <summary>A tether that lets the particles move freely up to <paramref name="maxLength"/> apart.</summary>
        public static DistanceConstraint Tether(int particleA, int particleB, float maxLength, float compliance = 0f) =>
            new(particleA, particleB, maxLength, compliance) { flags = DistanceConstraintFlags.Tether };

        /// <summary>A strut that keeps the particles at least <paramref name="minLength"/> apart.</summary>
        public static DistanceConstraint Strut(int particleA, int particleB, float minLength, float compliance = 0f,
            float damping = 0f) =>
            new(particleA, particleB, minLength, compliance, damping) { flags = DistanceConstraintFlags.Strut };
    }
}
