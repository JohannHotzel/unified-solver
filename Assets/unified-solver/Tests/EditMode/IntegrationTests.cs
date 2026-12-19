using NUnit.Framework;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    /// <summary>Unconstrained motion, kinematic particles and the ground plane.</summary>
    public class IntegrationTests
    {
        const float Tolerance = 1e-4f;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        // Starts 10 m from the origin: the velocity update must not lose float32 precision there (Small Steps §7).
        [TestCase(4)]
        [TestCase(20)]
        public void FreeFall_MatchesSymplecticEuler(int substeps)
        {
            var settings = SolverTestUtility.Settings(substeps);
            settings.gravity = new Vector3(0f, -9.81f, 0f);
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, 1);
            var x0 = new Vector3(0f, 10f, 0f);
            var v0 = new Vector3(1f, 2f, 0f);
            core.WriteParticles(slots, new[] { new ParticleState(x0, 1f) { velocity = v0 } });

            const int steps = 30;
            for (int i = 0; i < steps; i++)
                core.Step();

            // Symplectic Euler over N substeps of size h: v_N = v0 + N h g, x_N = x0 + N h v0 + h^2 g N (N + 1) / 2.
            int n = steps * settings.substeps;
            double h = settings.SubstepDeltaTime;
            Vector3 g = settings.gravity;
            var expectedV = (Vector3)((Vector3d(v0) + n * h * Vector3d(g)));
            var expectedX = (Vector3)(Vector3d(x0) + n * h * Vector3d(v0) + h * h * n * (n + 1) / 2.0 * Vector3d(g));

            ParticleState p = core.ReadParticle(slots[0]);
            AssertClose(p.position, expectedX);
            AssertClose(p.velocity, expectedV);
        }

        [Test]
        public void KinematicParticle_KeepsItsVelocityAndIgnoresGravity()
        {
            var settings = SolverTestUtility.Settings(substeps: 4);
            settings.gravity = new Vector3(0f, -9.81f, 0f);
            settings.groundPlane = true;
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, 1);
            var x0 = new Vector3(0f, -1f, 0f);
            var v = new Vector3(1f, 0f, 0f);
            core.WriteParticles(slots, new[] { new ParticleState(x0, 0f) { velocity = v } });

            for (int i = 0; i < 60; i++)
                core.Step();

            ParticleState p = core.ReadParticle(slots[0]);
            AssertClose(p.position, x0 + v, "a kinematic particle below the ground is not pushed out");
            AssertClose(p.velocity, v);
        }

        [Test]
        public void DroppedParticle_ComesToRestOnTheGround()
        {
            var settings = SolverTestUtility.Settings(substeps: 8);
            settings.gravity = new Vector3(0f, -9.81f, 0f);
            settings.groundPlane = true;
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, 1);
            core.WriteParticles(slots, new[] { new ParticleState(new Vector3(0f, 1f, 0f), 1f) });

            for (int i = 0; i < 120; i++)
                core.Step();

            ParticleState p = core.ReadParticle(slots[0]);
            Assert.That(p.position.y, Is.EqualTo(settings.particleRadius).Within(Tolerance));
            Assert.That(p.velocity.magnitude, Is.LessThan(1e-3f));
        }

        // Small Steps Eq. 10: overlap present at the start of a substep shrinks by at most v_max dt per substep.
        [Test]
        public void InitialOverlap_IsResolvedAtMaxDepenetrationSpeed()
        {
            var settings = SolverTestUtility.Settings(substeps: 8);
            settings.groundPlane = true;
            settings.maxDepenetrationSpeed = 1f;
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, 1);
            const float y0 = -0.5f;
            core.WriteParticles(slots, new[] { new ParticleState(new Vector3(0f, y0, 0f), 1f) });

            core.Step();

            float rise = core.ReadParticle(slots[0]).position.y - y0;
            Assert.That(rise, Is.EqualTo(settings.maxDepenetrationSpeed * settings.timeStep).Within(Tolerance));

            for (int i = 0; i < 59; i++)
                core.Step();

            Assert.That(core.ReadParticle(slots[0]).position.y, Is.GreaterThanOrEqualTo(settings.particleRadius - Tolerance),
                "after one second at 1 m/s the 0.55 m overlap is gone");
        }

        [Test]
        public void InitialOverlap_WithHighMaxSpeed_IsResolvedInOneSubstep()
        {
            var settings = SolverTestUtility.Settings(substeps: 8);
            settings.groundPlane = true;
            settings.maxDepenetrationSpeed = SolverSettings.MaxDepenetrationSpeedLimit;
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, 1);
            core.WriteParticles(slots, new[] { new ParticleState(new Vector3(0f, -0.5f, 0f), 1f) });

            core.Step();

            // The first substep projects the particle onto the ground and leaves it with v = 0.55 m / h upwards.
            float h = settings.SubstepDeltaTime;
            float expected = settings.particleRadius + (0.5f + settings.particleRadius) / h * (settings.timeStep - h);
            Assert.That(core.ReadParticle(slots[0]).position.y, Is.EqualTo(expected).Within(1e-3f));
        }

        static Vector3D Vector3d(Vector3 v) => new(v.x, v.y, v.z);

        static void AssertClose(Vector3 actual, Vector3 expected, string message = null)
        {
            Assert.That(Vector3.Distance(actual, expected), Is.LessThan(Tolerance),
                $"{message} expected {expected:F5}, got {actual:F5}");
        }

        /// <summary>Minimal double-precision vector for reference solutions.</summary>
        readonly struct Vector3D
        {
            readonly double x, y, z;

            public Vector3D(double x, double y, double z)
            {
                this.x = x;
                this.y = y;
                this.z = z;
            }

            public static Vector3D operator +(Vector3D a, Vector3D b) => new(a.x + b.x, a.y + b.y, a.z + b.z);
            public static Vector3D operator *(double s, Vector3D v) => new(s * v.x, s * v.y, s * v.z);
            public static explicit operator Vector3(Vector3D v) => new((float)v.x, (float)v.y, (float)v.z);
        }
    }
}
