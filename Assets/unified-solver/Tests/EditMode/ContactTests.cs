using NUnit.Framework;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Particle contacts and friction (Flex §6.1, Eq. 22-25) and the overlap limit of Small Steps Eq. 10. The bounds
    /// are derived in the comments of each test from the discrete update, not tuned to the measured results.
    /// </summary>
    public class ContactTests
    {
        const float G = 9.81f;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        // Two overlapping particles of different groups and masses 1 kg and 4 kg. Every substep may remove at most
        // v_max h of the initial overlap, so the relative speed never exceeds v_max. The corrections are weighted by
        // inverse mass, so the centre of mass stays where it is and the momentum stays zero.
        [Test]
        public void OverlappingPair_SeparatesWithMassWeightingAndBoundedSpeed()
        {
            var settings = SolverTestUtility.Settings(substeps: 8);
            settings.maxDepenetrationSpeed = 2f;
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, 2);
            float r = settings.particleRadius;
            var a = new ParticleState(new Vector3(0f, 1f, 0f), 1f, ParticlePhase.Make(0));
            var b = new ParticleState(new Vector3(r, 1f, 0f), 0.25f, ParticlePhase.Make(1));
            core.WriteParticles(slots, new[] { a, b });
            Vector3 centerOfMass = (a.position * 1f + b.position * 4f) / 5f;

            float maxRelativeSpeed = 0f;
            for (int i = 0; i < 30; i++)
            {
                core.Step();
                ParticleState pa = core.ReadParticle(slots[0]);
                ParticleState pb = core.ReadParticle(slots[1]);
                maxRelativeSpeed = Mathf.Max(maxRelativeSpeed, (pa.velocity - pb.velocity).magnitude);
                AssertClose((pa.position * 1f + pb.position * 4f) / 5f, centerOfMass, 1e-5f, "centre of mass");
                AssertClose(pa.velocity * 1f + pb.velocity * 4f, Vector3.zero, 1e-3f, "momentum");
            }

            ParticleState fa = core.ReadParticle(slots[0]);
            ParticleState fb = core.ReadParticle(slots[1]);
            Assert.That(Vector3.Distance(fa.position, fb.position), Is.GreaterThanOrEqualTo(2f * r - 1e-5f));
            Assert.That(maxRelativeSpeed, Is.LessThanOrEqualTo(settings.maxDepenetrationSpeed * 1.001f));
            Assert.That(maxRelativeSpeed, Is.GreaterThan(settings.maxDepenetrationSpeed * 0.9f),
                "the overlap of one radius takes several substeps, so the speed limit is reached");
        }

        // Same group without self-collision ignores each other; self-collision needs the flag on both particles.
        [TestCase(0, 0, 0, 0, false)]
        [TestCase(0, ParticlePhase.SelfCollide, 0, ParticlePhase.SelfCollide, true)]
        [TestCase(0, ParticlePhase.SelfCollide, 0, 0, false)]
        [TestCase(0, 0, 1, 0, true)]
        [TestCase(2, ParticlePhase.Fluid, 5, ParticlePhase.SelfCollide, true)]
        public void PhaseFilter_DecidesWhetherParticlesCollide(int groupA, int flagsA, int groupB, int flagsB,
            bool collide)
        {
            var settings = SolverTestUtility.Settings(substeps: 4);
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, 2);
            float r = settings.particleRadius;
            core.WriteParticles(slots, new[]
            {
                new ParticleState(Vector3.zero, 1f, ParticlePhase.Make(groupA, flagsA)),
                new ParticleState(new Vector3(r, 0f, 0f), 1f, ParticlePhase.Make(groupB, flagsB)),
            });

            for (int i = 0; i < 10; i++)
                core.Step();

            float distance = Vector3.Distance(core.ReadParticle(slots[0]).position,
                core.ReadParticle(slots[1]).position);
            if (collide)
                Assert.That(distance, Is.GreaterThanOrEqualTo(2f * r - 1e-5f));
            else
                Assert.That(distance, Is.EqualTo(r).Within(1e-6f));
        }

        // A particle slides on the ground at v0 = 2 m/s. Resting on the ground it sinks g h^2 per substep, which is
        // the depth that bounds the friction displacement, so the friction removes mu_k g h of speed per substep:
        // Coulomb friction with deceleration mu_k g. It stops after v0 / (mu_k g) = 0.510 s at the distance
        // v0^2 / (2 mu_k g) = 0.510 m. Static friction stops it once v < mu_s g h (0.01 m/s), so the distance is short
        // by less than 1e-4 m. Each substep advances by h times the speed at its end, which makes the discrete sum
        // shorter by about v0 h / 2 = 2 mm. Bound: 1 %.
        [Test]
        public void SlidingOnTheGround_StopsAtTheCoulombDistance()
        {
            var settings = SolverTestUtility.Settings(substeps: 8);
            settings.gravity = new Vector3(0f, -G, 0f);
            settings.groundPlane = true;
            settings.staticFriction = 0.5f;
            settings.dynamicFriction = 0.4f;
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, 1);
            const float v0 = 2f;
            float r = settings.particleRadius;
            core.WriteParticles(slots,
                new[] { new ParticleState(new Vector3(0f, r, 0f), 1f) { velocity = new Vector3(v0, 0f, 0f) } });

            float stopTime = v0 / (settings.dynamicFriction * G);
            float stopDistance = v0 * v0 / (2f * settings.dynamicFriction * G);

            int stepsBeforeStop = Mathf.FloorToInt(0.9f * stopTime / settings.timeStep);
            for (int i = 0; i < stepsBeforeStop; i++)
                core.Step();
            Assert.That(core.ReadParticle(slots[0]).velocity.x, Is.GreaterThan(0.05f), "still sliding at 90 %");

            for (int i = stepsBeforeStop; i < 60; i++)
                core.Step();
            ParticleState p = core.ReadParticle(slots[0]);
            TestContext.WriteLine($"stop distance {p.position.x:F4} m, expected {stopDistance:F4} m");
            Assert.That(p.position.x, Is.EqualTo(stopDistance).Within(0.01f * stopDistance));
            Assert.That(p.velocity.magnitude, Is.LessThan(1e-3f));
            Assert.That(p.position.y, Is.EqualTo(r).Within(1e-4f));
        }

        // A particle lands on the ground at a shallow angle in the middle of a step. Friction may only slow its
        // tangential motion down; it must never reverse it. The contact forms during the step, so its friction is
        // measured from the start of the substep: measured from the start of the step, it would also undo the flight
        // before the landing and throw the particle backwards. Bound: no backward speed and no speed gain beyond
        // float noise (1e-4 m/s), and the particle stops within the Coulomb time v0 / (mu_k g) = 0.08 s plus a step.
        [Test]
        public void LandingParticle_FrictionNeverReversesTheSlide()
        {
            var settings = SolverTestUtility.Settings(substeps: 8);
            settings.gravity = new Vector3(0f, -G, 0f);
            settings.groundPlane = true;
            settings.staticFriction = 0.5f;
            settings.dynamicFriction = 0.4f;
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, 1);
            float r = settings.particleRadius;
            const float v0 = 0.3f;
            core.WriteParticles(slots, new[]
            {
                new ParticleState(new Vector3(0f, r + 0.004f, 0f), 1f) { velocity = new Vector3(v0, -0.5f, 0f) },
            });

            float previous = v0;
            for (int i = 0; i < 30; i++)
            {
                core.Step();
                float vx = core.ReadParticle(slots[0]).velocity.x;
                Assert.That(vx, Is.GreaterThanOrEqualTo(-1e-4f), $"step {i}: slides backwards");
                Assert.That(vx, Is.LessThanOrEqualTo(previous + 1e-4f), $"step {i}: friction accelerated the particle");
                previous = vx;
            }

            int stopSteps = Mathf.CeilToInt(v0 / (settings.dynamicFriction * G) / settings.timeStep) + 1;
            Assert.That(stopSteps, Is.LessThan(30));
            Assert.That(previous, Is.LessThan(1e-3f), "stopped");
        }

        // An incline made by tilting gravity by theta against the ground. Per substep gravity moves the particle
        // g sin(theta) h^2 along the plane and g cos(theta) h^2 into it. Below tan(theta) = mu_s the tangential motion
        // is under the static threshold and removed completely: the particle does not move. Above it, it slides with
        // a = g (sin(theta) - mu_k cos(theta)) exactly, because both displacements scale with h^2. Bound: 1 %.
        [TestCase(20f)]
        [TestCase(35f)]
        [TestCase(50f)]
        public void Incline_HoldsBelowTheFrictionAngleAndSlidesAbove(float degrees)
        {
            var settings = SolverTestUtility.Settings(substeps: 8);
            float theta = degrees * Mathf.Deg2Rad;
            settings.gravity = G * new Vector3(Mathf.Sin(theta), -Mathf.Cos(theta), 0f);
            settings.groundPlane = true;
            settings.staticFriction = 0.5f;
            settings.dynamicFriction = 0.4f;
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, 1);
            float r = settings.particleRadius;
            core.WriteParticles(slots, new[] { new ParticleState(new Vector3(0f, r, 0f), 1f) });

            const int steps = 60;
            for (int i = 0; i < steps; i++)
                core.Step();

            ParticleState p = core.ReadParticle(slots[0]);
            float time = steps * settings.timeStep;
            if (Mathf.Tan(theta) < settings.staticFriction)
            {
                Assert.That(p.position.x, Is.EqualTo(0f).Within(1e-5f), "static friction holds");
                Assert.That(p.velocity.magnitude, Is.LessThan(1e-4f));
            }
            else
            {
                float a = G * (Mathf.Sin(theta) - settings.dynamicFriction * Mathf.Cos(theta));
                TestContext.WriteLine($"{degrees}°: speed {p.velocity.x:F4} m/s, expected {a * time:F4} m/s");
                Assert.That(p.velocity.x, Is.EqualTo(a * time).Within(0.01f * a * time));
            }
            Assert.That(p.position.y, Is.EqualTo(r).Within(1e-4f));
        }

        // A dynamic particle rests on top of a kinematic one while gravity is tilted by 20° (tan 20° = 0.36 < mu_s).
        // The contact normal is vertical, so this is the incline above with a particle as the partner: it must stay.
        // The normal tilts by about g sin(theta) h^2 / 2r = 1e-4 rad within a substep, a second-order effect that
        // would let the particle creep by at most micrometres in two seconds. Bound: 1e-4 m.
        [Test]
        public void ParticleOnKinematicParticle_IsHeldByStaticFriction()
        {
            var settings = SolverTestUtility.Settings(substeps: 8);
            float theta = 20f * Mathf.Deg2Rad;
            settings.gravity = G * new Vector3(Mathf.Sin(theta), -Mathf.Cos(theta), 0f);
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, 2);
            float r = settings.particleRadius;
            var top = new Vector3(0f, 2f * r, 0f);
            core.WriteParticles(slots, new[]
            {
                new ParticleState(Vector3.zero, 0f, ParticlePhase.Make(0)),
                new ParticleState(top, 1f, ParticlePhase.Make(1)),
            });

            for (int i = 0; i < 120; i++)
                core.Step();

            ParticleState p = core.ReadParticle(slots[1]);
            AssertClose(p.position, top, 1e-4f, "position");
            Assert.That(p.velocity.magnitude, Is.LessThan(1e-3f));
        }

        // A column of ten self-colliding particles on the ground (8 substeps, omega = 1). In equilibrium every particle
        // must be pushed up by delta = g h^2 per substep. An inner particle has two contacts, each moving it by half
        // of the overlap, averaged over 2 (Flex Eq. 12): (e_below - e_above) / 4 = delta. The top particle has one
        // contact: e / 2 = delta. So the overlaps from the top are 2, 6, 10, ... (4m + 2) delta, 162 delta in total
        // for nine contacts: 6.9 mm, 0.8 % of the 0.9 m column. Bound: 15 % around that value.
        [Test]
        public void Column_SettlesAtTheJacobiEquilibrium()
        {
            const int count = 10;
            var settings = SolverTestUtility.Settings(substeps: 8);
            settings.gravity = new Vector3(0f, -G, 0f);
            settings.groundPlane = true;
            settings.relaxation = 1f;
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, count);
            float r = settings.particleRadius;
            var states = new ParticleState[count];
            int phase = ParticlePhase.Make(0, ParticlePhase.SelfCollide);
            for (int i = 0; i < count; i++)
                states[i] = new ParticleState(new Vector3(0f, r + 2f * r * i, 0f), 1f, phase);
            core.WriteParticles(slots, states);

            for (int i = 0; i < 180; i++)
                core.Step();

            var all = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(all);
            var result = new ParticleState[count];
            for (int i = 0; i < count; i++)
                result[i] = all[slots[i]];
            float h = settings.SubstepDeltaTime;
            float expected = 162f * G * h * h;
            float compression = 2f * r * (count - 1) - (result[count - 1].position.y - result[0].position.y);
            TestContext.WriteLine($"compression {compression * 1000f:F2} mm, expected {expected * 1000f:F2} mm");
            Assert.That(compression, Is.EqualTo(expected).Within(0.15f * expected));
            Assert.That(result[0].position.y, Is.EqualTo(r).Within(1e-4f));
            foreach (ParticleState p in result)
            {
                Assert.That(Mathf.Abs(p.position.x) + Mathf.Abs(p.position.z), Is.LessThan(1e-6f), "column stays straight");
                Assert.That(p.velocity.magnitude, Is.LessThan(1e-3f), "column is at rest");
            }
        }

        static void AssertClose(Vector3 actual, Vector3 expected, float tolerance, string what) =>
            Assert.That(Vector3.Distance(actual, expected), Is.LessThan(tolerance),
                $"{what}: expected {expected:F6}, got {actual:F6}");
    }
}
