using System.Collections.Generic;
using NUnit.Framework;
using UnifiedSolver.Samples;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Acceptance test of phase 2, Flex Fig. 11: a sand castle of self-colliding particles. With position-based
    /// friction it is still a steep pile after 5 s; without friction it collapses. The bounds were fixed
    /// before the first run:
    ///   friction:    slope atan(H / R95) >= 30°, every particle slower than 0.1 m/s at the end
    ///   no friction: slope below 15°
    ///   both:        no NaN, no particle below the ground by more than 1 mm, the total energy sum m (v^2 / 2 + g y)
    ///                never above its initial value by more than 0.01 % (contacts and friction only dissipate; a
    ///                single particle may well outrun the free-fall speed, as the front of a dam break does), and no
    ///                pair overlap above 0.1 r at the end. The deepest steady overlap of a 15-layer column with two contacts per
    ///                particle is (4m + 2) g h^2 for m = 13 (see ContactTests.Column...): 2.3 mm at 8 substeps, 0.6 mm at
    ///                the 16 used here, below 0.1 r = 5 mm either way.
    /// H is the top of the pile above the ground, R95 the 95th percentile of the horizontal distance of the particle
    /// surfaces from the castle axis.
    ///
    /// Scene settings: 16 substeps and stack mass scaling k = 5 / m (Flex Eq. 21). Jacobi propagates support by one
    /// particle per substep, so a 15-layer castle at 8 substeps is soft: its top falls into the stack and bounces,
    /// and the tilted columns are kicked sideways (Flex §5.2 describes the same effect for stacks). Flex itself ran
    /// this scene with 2 steps of 12 iterations (Table 1).
    /// </summary>
    public class SandCastleTests
    {
        const float Radius = 0.75f;
        const float Height = 1.5f;
        const float Seconds = 5f;
        const float G = 9.81f;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        // The second pair of cases is the configuration of the sample scene, with the same bounds.
        [TestCase(true, 1f / 60f, 16)]
        [TestCase(false, 1f / 60f, 16)]
        [TestCase(true, 0.02f, 20)]
        [TestCase(false, 0.02f, 20)]
        public void SandCastle_KeepsASteepPileOnlyWithFriction(bool friction, float timeStep, int substeps)
        {
            var settings = new SolverSettings
            {
                timeStep = timeStep,
                substeps = substeps,
                iterations = 1,
                maxParticles = 4096,
                particleRadius = 0.05f,
                gravity = new Vector3(0f, -G, 0f),
                groundPlane = true,
                staticFriction = friction ? 0.5f : 0f,
                dynamicFriction = friction ? 0.4f : 0f,
                stackMassScale = 5f,
            };
            float r = settings.particleRadius;
            List<Vector3> positions = SandCastle.Positions(r, Radius, Height, Vector3.zero, seed: 1);

            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, positions.Count);
            int phase = ParticlePhase.Make(0, ParticlePhase.SelfCollide);
            var states = new ParticleState[positions.Count];
            for (int i = 0; i < states.Length; i++)
                states[i] = new ParticleState(positions[i], 1f, phase);
            core.WriteParticles(slots, states);

            var all = new ParticleState[core.ParticleCapacity];
            double initialEnergy = Energy(states);
            double maxEnergyGain = 0.0;
            float maxSpeedEver = 0f;
            float minY = float.MaxValue;
            int frames = Mathf.RoundToInt(Seconds / timeStep);
            for (int frame = 0; frame < frames; frame++)
            {
                core.Step();
                core.ReadParticles(all);
                foreach (int slot in slots)
                {
                    ParticleState p = all[slot];
                    if (!IsFinite(p.position) || !IsFinite(p.velocity))
                        Assert.Fail($"frame {frame}: particle {slot} is not finite");
                    maxSpeedEver = Mathf.Max(maxSpeedEver, p.velocity.magnitude);
                    minY = Mathf.Min(minY, p.position.y);
                }
                double energy = 0.0;
                foreach (int slot in slots)
                    energy += 0.5 * all[slot].velocity.sqrMagnitude + G * (double)all[slot].position.y;
                maxEnergyGain = System.Math.Max(maxEnergyGain, (energy - initialEnergy) / initialEnergy);
            }

            float top = float.MinValue;
            float maxSpeed = 0f;
            var distances = new float[slots.Length];
            for (int i = 0; i < slots.Length; i++)
            {
                ParticleState p = all[slots[i]];
                top = Mathf.Max(top, p.position.y + r);
                maxSpeed = Mathf.Max(maxSpeed, p.velocity.magnitude);
                distances[i] = new Vector2(p.position.x, p.position.z).magnitude + r;
            }
            System.Array.Sort(distances);
            float r95 = distances[(int)(0.95f * (distances.Length - 1))];
            float slope = Mathf.Atan2(top, r95) * Mathf.Rad2Deg;
            float maxOverlap = MaxOverlap(all, slots, r);

            TestContext.WriteLine($"friction {friction}: {slots.Length} particles, H {top:F3} m, R95 {r95:F3} m, " +
                $"slope {slope:F1}°, max speed at the end {maxSpeed:F4} m/s, max speed ever {maxSpeedEver:F3} m/s, " +
                $"max energy gain {maxEnergyGain:E2}, min y {minY:F5} m, max overlap {maxOverlap * 1000f:F2} mm");

            Assert.That(minY, Is.GreaterThanOrEqualTo(r - 1e-3f), "ground penetration");
            Assert.That(maxEnergyGain, Is.LessThanOrEqualTo(1e-4), "energy gain");
            Assert.That(maxOverlap, Is.LessThan(0.1f * r), "pair overlap");
            if (friction)
            {
                Assert.That(slope, Is.GreaterThanOrEqualTo(30f), "steep pile");
                Assert.That(maxSpeed, Is.LessThan(0.1f), "pile at rest");
            }
            else
            {
                Assert.That(slope, Is.LessThan(15f), "collapsed");
            }
        }

        // Unit masses: kinetic plus potential energy above the ground.
        static double Energy(ParticleState[] states)
        {
            double energy = 0.0;
            foreach (ParticleState p in states)
                energy += 0.5 * p.velocity.sqrMagnitude + G * (double)p.position.y;
            return energy;
        }

        static float MaxOverlap(ParticleState[] all, int[] slots, float r)
        {
            // Brute force is fast enough for a few thousand particles and does not depend on the solver's own grid.
            float maxOverlap = 0f;
            float contactSq = 4f * r * r;
            for (int i = 0; i < slots.Length; i++)
            {
                Vector3 a = all[slots[i]].position;
                for (int j = i + 1; j < slots.Length; j++)
                {
                    float distanceSq = (a - all[slots[j]].position).sqrMagnitude;
                    if (distanceSq < contactSq)
                        maxOverlap = Mathf.Max(maxOverlap, 2f * r - Mathf.Sqrt(distanceSq));
                }
            }
            return maxOverlap;
        }

        static bool IsFinite(Vector3 v) => float.IsFinite(v.x) && float.IsFinite(v.y) && float.IsFinite(v.z);
    }
}
