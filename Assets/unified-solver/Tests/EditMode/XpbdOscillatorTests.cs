using System;
using NUnit.Framework;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// XPBD §6.1 and Fig. 2: a simple harmonic oscillator modelled as a distance constraint with rest length 1,
    /// initial length 1.5, compliance α = 0.001 and mass 1. XPBD solves the implicit Euler equations of motion,
    /// so it reproduces the implicit Euler reference independently of the iteration count; smaller substeps
    /// reduce the numerical damping and approach the analytic solution (Small Steps §3).
    /// </summary>
    public class XpbdOscillatorTests
    {
        const double RestLength = 1.0;
        const double InitialLength = 1.5;
        const float Compliance = 0.001f;
        const int Frames = 100;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        [TestCase(1)]
        [TestCase(4)]
        [TestCase(16)]
        public void MatchesImplicitEulerReference(int substeps)
        {
            double[] simulated = Simulate(substeps, iterations: 1, damping: 0f);
            double[] reference = ImplicitEuler(substeps);

            double error = MaxDifference(simulated, reference);
            TestContext.WriteLine($"substeps {substeps}: max |XPBD - implicit Euler| = {error:E2}");
            Assert.That(error, Is.LessThan(2e-4));
        }

        [Test]
        public void IsIndependentOfIterationCount()
        {
            double[] oneIteration = Simulate(substeps: 4, iterations: 1, damping: 0f);
            double[] tenIterations = Simulate(substeps: 4, iterations: 10, damping: 0f);

            double difference = MaxDifference(oneIteration, tenIterations);
            TestContext.WriteLine($"max |1 iteration - 10 iterations| = {difference:E2}");
            Assert.That(difference, Is.LessThan(2e-4));
        }

        [Test]
        public void ConvergesToAnalyticSolutionWithSubsteps()
        {
            double[] analytic = Analytic();
            double error4 = MaxDifference(Simulate(4, 1, 0f), analytic);
            double error16 = MaxDifference(Simulate(16, 1, 0f), analytic);
            double error64 = MaxDifference(Simulate(64, 1, 0f), analytic);

            TestContext.WriteLine($"max error vs analytic: 4 substeps {error4:F4}, 16 {error16:F4}, 64 {error64:F4}");
            Assert.That(error16, Is.LessThan(error4));
            Assert.That(error64, Is.LessThan(error16 / 2.0));
        }

        // XPBD Eq. 26: constraint damping removes energy on top of the implicit Euler damping.
        [Test]
        public void ConstraintDamping_ReducesAmplitude()
        {
            const int frames = 120;
            double undamped = LateAmplitude(Simulate(16, 1, damping: 0f, frames));
            double damped = LateAmplitude(Simulate(16, 1, damping: 1f, frames));

            TestContext.WriteLine($"amplitude after 2 s: β = 0 → {undamped:F4}, β = 1 → {damped:F4}");
            Assert.That(damped, Is.LessThan(undamped / 2.0));
        }

        static double[] Simulate(int substeps, int iterations, float damping, int frames = Frames)
        {
            using var core = new SolverCore(SolverTestUtility.Settings(substeps, iterations));
            int[] slots = SolverTestUtility.Allocate(core, 2);
            core.WriteParticles(slots, new[]
            {
                new ParticleState(Vector3.zero, 0f),
                new ParticleState(new Vector3((float)InitialLength, 0f, 0f), 1f),
            });
            core.AddDistanceConstraint(new DistanceConstraint(slots[0], slots[1], (float)RestLength, Compliance, damping));

            var x = new double[frames];
            for (int f = 0; f < frames; f++)
            {
                core.Step();
                x[f] = core.ReadParticle(slots[1]).position.x;
            }
            return x;
        }

        // Exact solution of the implicit Euler discretisation with stiffness k = 1/α and unit mass:
        // v' = (v - h k u) / (1 + h² k), u' = u + h v', where u is the offset from the rest length.
        static double[] ImplicitEuler(int substeps)
        {
            double k = 1.0 / Compliance;
            double h = 1.0 / 60.0 / substeps;
            double u = InitialLength - RestLength;
            double v = 0.0;
            var x = new double[Frames];
            for (int f = 0; f < Frames; f++)
            {
                for (int s = 0; s < substeps; s++)
                {
                    v = (v - h * k * u) / (1.0 + h * h * k);
                    u += h * v;
                }
                x[f] = RestLength + u;
            }
            return x;
        }

        static double[] Analytic()
        {
            double omega = Math.Sqrt(1.0 / Compliance);
            var x = new double[Frames];
            for (int f = 0; f < Frames; f++)
                x[f] = RestLength + (InitialLength - RestLength) * Math.Cos(omega * (f + 1) / 60.0);
            return x;
        }

        // Largest offset from the rest length over the last 12 frames, about one period.
        static double LateAmplitude(double[] x)
        {
            double amplitude = 0.0;
            for (int f = x.Length - 12; f < x.Length; f++)
                amplitude = Math.Max(amplitude, Math.Abs(x[f] - RestLength));
            return amplitude;
        }

        static double MaxDifference(double[] a, double[] b)
        {
            double max = 0.0;
            for (int i = 0; i < a.Length; i++)
                max = Math.Max(max, Math.Abs(a[i] - b[i]));
            return max;
        }
    }
}
