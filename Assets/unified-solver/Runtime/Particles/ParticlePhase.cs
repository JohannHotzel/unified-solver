using System;

namespace UnifiedSolver
{
    /// <summary>
    /// A particle's phase packs a group id and behaviour flags into one int (Flex §3). The group decides which
    /// particles collide with each other; the flags select the material model.
    /// </summary>
    public static class ParticlePhase
    {
        /// <summary>Bits 0–19 hold the group id.</summary>
        public const int GroupMask = 0x000fffff;

        /// <summary>Particles of the same group collide with each other.</summary>
        public const int SelfCollide = 1 << 20;

        /// <summary>The particle takes part in the fluid density constraint.</summary>
        public const int Fluid = 1 << 21;

        /// <summary>
        /// Not drawn by the <see cref="Rendering.ParticleRenderer"/>: for particles that an actor renders itself, such
        /// as cloth and ropes. Does not change the simulation.
        /// </summary>
        public const int Hidden = 1 << 22;

        /// <summary>
        /// Together with <see cref="Fluid"/>: the fluid is a gas (Flex §7.2). Gas feels gravity only while it is hot
        /// (<see cref="SolverSettings.gasBuoyancy"/>), drag where it borders free air, baroclinic turbulence and its
        /// own cohesion; smoke drawn by diffuse particles follows its velocity. Ignored without the fluid flag.
        /// </summary>
        public const int Gas = 1 << 23;

        /// <summary>
        /// Together with <see cref="Gas"/>: the particle leaves the simulation like one that entered a drain
        /// (<see cref="SolverCore.ParticlesDrained"/>) once no diffuse particle came within the kernel radius during a
        /// simulated frame (Flex §7.2.2), so an open plume has gas only where its smoke is.
        /// </summary>
        public const int NeedsSmoke = 1 << 24;

        public const int FlagsMask = SelfCollide | Fluid | Hidden | Gas | NeedsSmoke;

        public static int Make(int group, int flags = 0)
        {
            if (group < 0 || group > GroupMask)
                throw new ArgumentOutOfRangeException(nameof(group), group, $"group must be in [0, {GroupMask}]");
            if ((flags & ~FlagsMask) != 0)
                throw new ArgumentOutOfRangeException(nameof(flags), flags, "unknown phase flags");
            return group | flags;
        }

        public static int Group(int phase) => phase & GroupMask;

        public static bool HasFlags(int phase, int flags) => (phase & flags) == flags;
    }
}
