using System;
using NUnit.Framework;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    public class SolverCoreTests
    {
        [SetUp]
        public void RequireComputeShaders()
        {
            Assume.That(SystemInfo.supportsComputeShaders, "needs a graphics device with compute shader support");
        }

        [Test]
        public void Simulate_RunsDueStepsAndUpdatesStats()
        {
            var settings = new SolverSettings { timeStep = 1f / 60f, maxStepsPerFrame = 2 };
            using var core = new SolverCore(settings);

            Assert.That(core.Simulate(1f / 60f), Is.EqualTo(1));
            Assert.That(core.Simulate(0f), Is.EqualTo(0));
            Assert.That(core.Stats.StepsLastFrame, Is.EqualTo(0));

            core.Step();

            Assert.That(core.Stats.StepsLastFrame, Is.EqualTo(1));
            Assert.That(core.Stats.TotalSteps, Is.EqualTo(2));
            Assert.That(core.Stats.SimulatedTime, Is.EqualTo(2.0 / 60.0).Within(1e-6));
        }

        [Test]
        public void Simulate_ReportsDroppedSteps()
        {
            var settings = new SolverSettings { timeStep = 0.01f, maxStepsPerFrame = 2 };
            using var core = new SolverCore(settings);

            Assert.That(core.Simulate(0.05f), Is.EqualTo(2));
            Assert.That(core.Stats.DroppedSteps, Is.EqualTo(3));
        }

        [Test]
        public void Simulate_PicksUpSettingChanges()
        {
            var settings = new SolverSettings { timeStep = 0.01f, maxStepsPerFrame = 8 };
            using var core = new SolverCore(settings);

            settings.timeStep = 0.005f;

            Assert.That(core.Simulate(0.01f), Is.EqualTo(2));
        }

        [Test]
        public void DisposedCore_Throws()
        {
            var core = new SolverCore(new SolverSettings());
            core.Dispose();

            Assert.That(core.IsDisposed);
            Assert.Throws<ObjectDisposedException>(() => core.Simulate(0.1f));
            Assert.Throws<ObjectDisposedException>(() => core.Step());
            Assert.DoesNotThrow(() => core.Dispose());
        }
    }
}
