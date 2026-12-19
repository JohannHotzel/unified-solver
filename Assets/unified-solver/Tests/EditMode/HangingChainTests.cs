using NUnit.Framework;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Small Steps §6.1 and Fig. 3 (left): a chain of 20 particles of 1 kg, connected by inextensible distance
    /// constraints with rest length 0.01 m, hangs from a fixed particle under gravity. The stretch of the chain is
    /// the constraint error. With the same budget, n substeps of one iteration reduce it far more than one step of
    /// n iterations: the error of a step scales with Δt², while extra iterations converge only linearly.
    /// </summary>
    public class HangingChainTests
    {
        const int Particles = 20;
        const float RestLength = 0.01f;
        const int Frames = 300;
        const int AveragedFrames = 60;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        [TestCase(10)]
        [TestCase(20)]
        public void SubstepsReduceStretchMoreThanIterations(int n)
        {
            double iterationStretch = MeanStretch(substeps: 1, iterations: n);
            double substepStretch = MeanStretch(substeps: n, iterations: 1);
            double ratio = iterationStretch / substepStretch;

            TestContext.WriteLine($"n = {n}: stretch with {n} iterations {iterationStretch:F5} m, " +
                $"with {n} substeps {substepStretch:F6} m, ratio {ratio:F1}");
            Assert.That(substepStretch, Is.GreaterThan(0.0), "an inextensible chain still stretches a little");
            Assert.That(ratio, Is.GreaterThanOrEqualTo(n / 2.0));
        }

        // Average stretch of the chain (rest position minus position of the bottom particle) over the last frames.
        static double MeanStretch(int substeps, int iterations)
        {
            var settings = SolverTestUtility.Settings(substeps, iterations);
            settings.gravity = new Vector3(0f, -10f, 0f);
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, Particles);

            var states = new ParticleState[Particles];
            for (int i = 0; i < Particles; i++)
                states[i] = new ParticleState(new Vector3(0f, -i * RestLength, 0f), i == 0 ? 0f : 1f);
            core.WriteParticles(slots, states);

            var constraints = new DistanceConstraint[Particles - 1];
            for (int i = 0; i < constraints.Length; i++)
                constraints[i] = new DistanceConstraint(slots[i], slots[i + 1], RestLength);
            core.AddDistanceConstraints(constraints, new int[constraints.Length]);

            double restBottom = -(Particles - 1) * RestLength;
            double sum = 0.0;
            for (int f = 0; f < Frames; f++)
            {
                core.Step();
                if (f >= Frames - AveragedFrames)
                    sum += restBottom - core.ReadParticle(slots[Particles - 1]).position.y;
            }
            return sum / AveragedFrames;
        }
    }
}
