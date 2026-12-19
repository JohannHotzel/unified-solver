using NUnit.Framework;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    static class SolverTestUtility
    {
        public static void RequireComputeShaders() =>
            Assume.That(SystemInfo.supportsComputeShaders, "needs a graphics device with compute shader support");

        /// <summary>Small pool, no ground, no gravity: each test switches on what it needs.</summary>
        public static SolverSettings Settings(int substeps = 1, int iterations = 1) => new()
        {
            timeStep = 1f / 60f,
            substeps = substeps,
            iterations = iterations,
            maxParticles = 64,
            gravity = Vector3.zero,
            groundPlane = false,
        };

        public static int[] Allocate(SolverCore core, int count)
        {
            var slots = new int[count];
            Assert.That(core.TryAllocateParticles(slots), Is.True, "particle pool too small");
            return slots;
        }
    }
}
