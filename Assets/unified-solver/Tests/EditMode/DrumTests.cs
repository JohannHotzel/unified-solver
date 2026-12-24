using System.Collections.Generic;
using NUnit.Framework;
using UnifiedSolver.Samples;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Phase 3 acceptance test: granular material in a drum of kinematic boxes that turns about z (Flex §9, Fig. 12
    /// style). Froude number w^2 R / g = 0.07: the rolling regime, where friction lifts the bed on the rising side
    /// until it avalanches, so the free surface tilts and the centre of mass moves to the rising side. Without any
    /// friction the walls cannot drag the material and the bed stays level.
    /// </summary>
    public class DrumTests
    {
        const float Radius = 1.2f;
        const float Depth = 0.8f;
        const float AngularSpeed = 0.75f;
        const float G = 9.81f;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        // Bounds fixed before the first run:
        // - with friction the bed tilts by at least 15 degrees and its centre of mass sits at least 10 degrees
        //   towards the rising side (granular drums in this regime show 25-40 degrees);
        // - without friction (walls and particles) both stay within 3 degrees of level;
        // - nothing escapes: every particle stays within R + 0.1 r of the axis and between the end caps;
        // - no NaN, and no particle is faster than the wall speed plus the speed of a fall through the drum,
        //   w R + sqrt(4 g R).
        // The second pair of cases is the configuration of the sample scene, with the same bounds.
        [TestCase(true, 1f / 60f, 16)]
        [TestCase(false, 1f / 60f, 16)]
        [TestCase(true, 0.02f, 20)]
        [TestCase(false, 0.02f, 20)]
        public void RotatingDrum_TiltsTheBedOnlyWithFriction(bool friction, float timeStep, int substeps)
        {
            var settings = SolverTestUtility.Settings(substeps);
            settings.timeStep = timeStep;
            settings.maxParticles = 2048;
            settings.gravity = new Vector3(0f, -G, 0f);
            settings.staticFriction = friction ? 0.5f : 0f;
            settings.dynamicFriction = friction ? 0.4f : 0f;
            using var core = new SolverCore(settings);
            float r = settings.particleRadius;
            float wallStatic = friction ? 0.5f : 0f;
            float wallDynamic = friction ? 0.4f : 0f;

            List<Vector3> positions = RotatingDrum.Positions(r, Vector3.zero, Radius, Depth, 0.9f, seed: 3);
            TestContext.WriteLine($"{positions.Count} particles");
            Assert.That(positions.Count, Is.InRange(700, 1200), "test setup");
            int[] slots = SolverTestUtility.Allocate(core, positions.Count);
            int phase = ParticlePhase.Make(0, ParticlePhase.SelfCollide);
            var states = new ParticleState[positions.Count];
            for (int i = 0; i < states.Length; i++)
                states[i] = new ParticleState(positions[i], 1f, phase);
            core.WriteParticles(slots, states);

            var shapes = new SolverColliderShape[RotatingDrum.ShapeCount];
            var all = new ParticleState[core.ParticleCapacity];
            float dt = settings.timeStep;
            int settleSteps = Mathf.RoundToInt(1f / dt);
            int spinSteps = Mathf.RoundToInt(9f / dt);
            int measureFrom = Mathf.RoundToInt(5f / dt);
            float maxSpeedBound = AngularSpeed * Radius + Mathf.Sqrt(4f * G * Radius);
            float maxSpeed = 0f;
            float tiltSum = 0f;
            float comSum = 0f;
            int samples = 0;

            for (int step = 0; step < settleSteps + spinSteps; step++)
            {
                int spun = step - settleSteps + 1;
                float angle = spun > 0 ? AngularSpeed * dt * spun : 0f;
                RotatingDrum.Shapes(shapes, Vector3.zero, Radius, Depth, angle, wallStatic, wallDynamic, 100);
                core.SetColliders(shapes);
                core.Step();

                core.ReadParticles(all);
                double sx = 0, sy = 0;
                foreach (int slot in slots)
                {
                    ParticleState p = all[slot];
                    Assert.That(float.IsFinite(p.position.x + p.position.y + p.position.z + p.velocity.x +
                        p.velocity.y + p.velocity.z), $"NaN at step {step}");
                    float axisDistance = new Vector2(p.position.x, p.position.y).magnitude;
                    Assert.That(axisDistance, Is.LessThanOrEqualTo(Radius + 0.1f * r), $"escaped at step {step}");
                    Assert.That(Mathf.Abs(p.position.z), Is.LessThanOrEqualTo(0.5f * Depth - 0.9f * r),
                        $"escaped through a cap at step {step}");
                    maxSpeed = Mathf.Max(maxSpeed, p.velocity.magnitude);
                    sx += p.position.x;
                    sy += p.position.y;
                }

                if (spun < measureFrom || spun % 15 != 0)
                    continue;

                double mx = sx / slots.Length, my = sy / slots.Length;
                double cxx = 0, cyy = 0, cxy = 0;
                foreach (int slot in slots)
                {
                    double dx = all[slot].position.x - mx, dy = all[slot].position.y - my;
                    cxx += dx * dx;
                    cyy += dy * dy;
                    cxy += dx * dy;
                }
                tiltSum += (float)(0.5 * System.Math.Atan2(2.0 * cxy, cxx - cyy)) * Mathf.Rad2Deg;
                comSum += (float)System.Math.Atan2(mx, -my) * Mathf.Rad2Deg;
                samples++;
            }

            float tilt = tiltSum / samples;
            float com = comSum / samples;
            TestContext.WriteLine($"tilt {tilt:F1} deg, centre of mass {com:F1} deg over {samples} samples; " +
                $"max speed {maxSpeed:F2} m/s (bound {maxSpeedBound:F2})");
            Assert.That(maxSpeed, Is.LessThanOrEqualTo(maxSpeedBound));
            if (friction)
            {
                Assert.That(tilt, Is.GreaterThanOrEqualTo(15f));
                Assert.That(com, Is.GreaterThanOrEqualTo(10f));
            }
            else
            {
                Assert.That(Mathf.Abs(tilt), Is.LessThanOrEqualTo(3f));
                Assert.That(Mathf.Abs(com), Is.LessThanOrEqualTo(3f));
            }
        }
    }
}
