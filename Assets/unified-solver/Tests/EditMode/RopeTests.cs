using System.Collections.Generic;
using NUnit.Framework;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    public class RopeTests
    {
        const float G = 9.81f;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        // A 2 m rope (41 particles, 0.1 kg/m, inextensible, bending negligible) is pinned at one end and released
        // horizontally with a 2 kg weight at the other. For a point mass on a massless string the tension is
        // 3 m g sin(phi) at the angle phi below the horizontal: 58.9 N at the bottom, reached after about 0.84 s.
        // The rope's own mass adds tension, and so does its initial sag being pulled straight: a double precision
        // model of the same discretisation (Gauss-Seidel along the rope, 32 substeps) gives 64 N at the bottom and
        // passes 45 N already at 35° (0.50 s); breaking waits for the overload to last about a step (one more
        // step). Tension is highest at the anchor. So a 45 N rope breaks in the first quarter swing, between 20° and
        // 80° below the horizontal and between 0.3 s and 0.9 s, within the first tenth of the rope, and the break
        // releases the rope, so only one to three links break (the links form one break group, which allows one per
        // step). A 90 N rope survives the first swing (1.5 s, past the bottom). Without damping the weight never
        // rises above its release height (1 cm tolerance).
        [TestCase(45f, true)]
        [TestCase(90f, false)]
        public void Pendulum_BreaksOnlyAboveItsBreakForce(float breakForce, bool breaks)
        {
            var settings = SolverTestUtility.Settings(substeps: 32);
            settings.gravity = new Vector3(0f, -G, 0f);
            using var core = new SolverCore(settings);
            const int n = 41;
            var points = new Vector3[n];
            for (int i = 0; i < n; i++)
                points[i] = new Vector3(2f * i / (n - 1), 0f, 0f);
            RopeSettings rope = RopeSettings.Default;
            rope.massPerLength = 0.1f;
            rope.bendCompliance = 1f;
            rope.breakForce = breakForce;
            using var instance = new RopeInstance(core, points, rope, endMass: 2f);
            var broken = new List<int>();
            instance.LinksBroken += links => broken.AddRange(links);

            int weight = instance.Slots[n - 1];
            int breakStep = -1;
            float breakAngle = float.NaN;
            float highest = float.NegativeInfinity;
            float lowest = float.PositiveInfinity;
            int steps = breaks ? 60 : 90;
            for (int step = 0; step < steps; step++)
            {
                // Breaks are read back asynchronously, as in a running scene: the step requests the read back and the
                // next step delivers what has arrived. Unity completes such requests in its frame loop, which a test
                // does not run, so the test waits for them here; a break then arrives with the next step.
                core.Step();
                Vector3 x = core.ReadParticle(weight).position;
                UnityEngine.Rendering.AsyncGPUReadback.WaitAllRequests();
                Assert.That(float.IsFinite(x.x) && float.IsFinite(x.y) && float.IsFinite(x.z), Is.True,
                    $"weight position not finite at step {step}");
                if (breakStep < 0 && broken.Count > 0)
                {
                    breakStep = step;
                    breakAngle = Mathf.Atan2(-x.y, x.x) * Mathf.Rad2Deg;
                }
                if (breakStep < 0)
                {
                    highest = Mathf.Max(highest, x.y);
                    lowest = Mathf.Min(lowest, x.y);
                }
            }

            TestContext.WriteLine(breakStep >= 0
                ? $"broke at t = {(breakStep + 1) / 60f:F3} s, {breakAngle:F1}° below the horizontal; links " +
                  string.Join(", ", broken)
                : $"intact; weight between y = {lowest:F3} and {highest:F4} m");
            if (breaks)
            {
                Assert.That(breakStep, Is.GreaterThanOrEqualTo(0), "the rope did not break");
                Assert.That((breakStep + 1) / 60f, Is.InRange(0.3f, 0.9f));
                Assert.That(breakAngle, Is.InRange(20f, 80f));
                Assert.That(broken.Count, Is.InRange(1, 3));
                Assert.That(broken[0], Is.LessThan(4));
            }
            else
            {
                Assert.That(broken, Is.Empty);
                Assert.That(lowest, Is.LessThan(-1.9f), "the weight did not swing through the bottom");
            }
            Assert.That(highest, Is.LessThan(0.01f));
        }
    }
}
