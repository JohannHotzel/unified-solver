using System;
using NUnit.Framework;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    public class SolverCoreTests
    {
        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        [Test]
        public void Simulate_RunsDueStepsAndUpdatesStats()
        {
            var settings = new SolverSettings { timeStep = 1f / 60f, maxStepsPerFrame = 2, maxParticles = 64 };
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
            var settings = new SolverSettings { timeStep = 0.01f, maxStepsPerFrame = 2, maxParticles = 64 };
            using var core = new SolverCore(settings);

            Assert.That(core.Simulate(0.05f), Is.EqualTo(2));
            Assert.That(core.Stats.DroppedSteps, Is.EqualTo(3));
        }

        [Test]
        public void Simulate_PicksUpSettingChanges()
        {
            var settings = new SolverSettings { timeStep = 0.01f, maxStepsPerFrame = 8, maxParticles = 64 };
            using var core = new SolverCore(settings);

            settings.timeStep = 0.005f;

            Assert.That(core.Simulate(0.01f), Is.EqualTo(2));
        }

        [Test]
        public void DisposedCore_Throws()
        {
            var core = new SolverCore(SolverTestUtility.Settings());
            core.Dispose();

            Assert.That(core.IsDisposed);
            Assert.Throws<ObjectDisposedException>(() => core.Simulate(0.1f));
            Assert.Throws<ObjectDisposedException>(() => core.Step());
            Assert.Throws<ObjectDisposedException>(() => core.TryAllocateParticles(new int[1]));
            Assert.DoesNotThrow(() => core.Dispose());
        }

        [Test]
        public void WrittenParticles_ReadBackUnchanged()
        {
            using var core = new SolverCore(SolverTestUtility.Settings());
            int[] slots = SolverTestUtility.Allocate(core, 2);
            var states = new[]
            {
                new ParticleState(new Vector3(1f, 2f, 3f), 0.5f, ParticlePhase.Make(7)) { velocity = new Vector3(4f, 5f, 6f) },
                new ParticleState(new Vector3(-1f, 0f, 1f), 0f),
            };

            core.WriteParticles(slots, states);

            Assert.That(core.ReadParticle(slots[0]), Is.EqualTo(states[0]));
            Assert.That(core.ReadParticle(slots[1]), Is.EqualTo(states[1]));
        }

        [Test]
        public void WriteParticles_RejectsInvalidInput()
        {
            using var core = new SolverCore(SolverTestUtility.Settings());
            int[] slots = SolverTestUtility.Allocate(core, 1);

            Assert.Throws<ArgumentException>(() =>
                core.WriteParticles(new[] { slots[0] + 1 }, new[] { new ParticleState(Vector3.zero, 1f) }));
            Assert.Throws<ArgumentException>(() =>
                core.WriteParticles(slots, new[] { new ParticleState(new Vector3(float.NaN, 0f, 0f), 1f) }));
            Assert.Throws<ArgumentException>(() =>
                core.WriteParticles(slots, new[] { new ParticleState(Vector3.zero, -1f) }));
            Assert.Throws<ArgumentException>(() => core.WriteParticles(slots, Array.Empty<ParticleState>()));
        }

        [Test]
        public void FreedParticles_AreNotSimulated()
        {
            var settings = SolverTestUtility.Settings();
            settings.gravity = new Vector3(0f, -10f, 0f);
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, 2);
            var start = new Vector3(0f, 5f, 0f);
            core.WriteParticles(slots, new[] { new ParticleState(start, 1f), new ParticleState(start, 1f) });

            core.FreeParticles(new[] { slots[1] });
            for (int i = 0; i < 10; i++)
                core.Step();

            Assert.That(core.ParticleCount, Is.EqualTo(1));
            Assert.That(core.ReadParticle(slots[0]).position.y, Is.LessThan(start.y));
            Assert.That(core.ReadParticle(slots[1]).position, Is.EqualTo(start));
        }

        [Test]
        public void DistanceConstraints_AreValidatedAndReused()
        {
            using var core = new SolverCore(SolverTestUtility.Settings());
            int[] slots = SolverTestUtility.Allocate(core, 3);

            Assert.Throws<ArgumentOutOfRangeException>(() =>
                core.AddDistanceConstraint(new DistanceConstraint(slots[0], core.ParticleCapacity, 1f)));
            Assert.Throws<ArgumentException>(() =>
                core.AddDistanceConstraint(new DistanceConstraint(slots[0], slots[0], 1f)));
            Assert.Throws<ArgumentOutOfRangeException>(() =>
                core.AddDistanceConstraint(new DistanceConstraint(slots[0], slots[1], 1f, compliance: -1f)));
            Assert.That(core.DistanceConstraintCount, Is.EqualTo(0));

            int a = core.AddDistanceConstraint(new DistanceConstraint(slots[0], slots[1], 1f));
            int b = core.AddDistanceConstraint(new DistanceConstraint(slots[1], slots[2], 2f));
            core.RemoveDistanceConstraints(new[] { a });

            Assert.Throws<ArgumentException>(() => core.RemoveDistanceConstraints(new[] { a }));
            Assert.Throws<ArgumentException>(() => core.RemoveDistanceConstraints(new[] { b, b }));
            Assert.That(core.GetDistanceConstraint(b).restLength, Is.EqualTo(2f));

            int c = core.AddDistanceConstraint(new DistanceConstraint(slots[0], slots[2], 3f));

            Assert.That(c, Is.EqualTo(a), "the hole left by a removed constraint is reused");
            Assert.That(core.DistanceConstraintCount, Is.EqualTo(2));
        }
    }
}
