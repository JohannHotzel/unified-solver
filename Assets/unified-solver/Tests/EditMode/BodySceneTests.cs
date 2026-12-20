using System;
using System.Collections.Generic;
using System.Diagnostics;
using NUnit.Framework;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Acceptance test of phase 5, Flex Fig. 9: 1000 non-convex bodies form a pile. Rings (torus, 40 particles each,
    /// Flex used 44) start on a 10 x 10 x 10 grid with random orientations and fall into a box of four walls. The
    /// bounds were fixed before the first run, after 8 s:
    ///  - no NaN;
    ///  - at rest: every particle slower than 0.05 m/s;
    ///  - rigid: no particle farther than 1 mm from its place in its body's pose;
    ///  - no interpenetration: particles of different bodies at least 0.9 · 2r apart. Resting contacts sink by
    ///    about (4m + 2) g h² for m particle layers (see SandCastleTests); for ~20 layers at 8 substeps that is
    ///    3.5 mm, below 0.1 · 2r = 5 mm;
    ///  - no energy gain: the total energy sum m (v² / 2 + g y), sampled every 0.25 s, never above its initial
    ///    value by more than 0.1 %. Contacts, friction and the rigid projection only dissipate; the top rings fall
    ///    up to about 7 m/s, faster than the contact search covers in one step, and the distance field must push
    ///    them back out without adding energy.
    /// The GPU time per step is reported. Scene settings like the sample: 8 substeps, collision margin 1 r, stack
    /// mass scaling k = 2 / m.
    /// </summary>
    public class BodySceneTests
    {
        const float G = 9.81f;
        const float R = 0.025f;
        const float Major = 0.12f;
        const float Minor = 0.045f;
        const int PerAxis = 10;
        const float GridSpacing = 0.36f;
        const float HalfWidth = 1.9f;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        [Test]
        public void RingPile_ComesToRestWithoutInterpenetration()
        {
            var settings = new SolverSettings
            {
                timeStep = 1f / 60f,
                substeps = 8,
                iterations = 1,
                maxParticles = 65536,
                particleRadius = R,
                gravity = new Vector3(0f, -G, 0f),
                groundPlane = true,
                collisionMargin = 1f,
                stackMassScale = 2f,
            };
            BodyShape ring = BodyShape.Torus(Major, Minor, R);
            using var core = new SolverCore(settings);
            core.SetColliders(Walls());

            var random = new System.Random(1);
            var bodies = new List<BodyInstance>();
            try
            {
                for (int y = 0; y < PerAxis; y++)
                for (int z = 0; z < PerAxis; z++)
                for (int x = 0; x < PerAxis; x++)
                {
                    var position = new Vector3((x - 0.5f * (PerAxis - 1)) * GridSpacing, 0.3f + y * GridSpacing,
                        (z - 0.5f * (PerAxis - 1)) * GridSpacing);
                    bodies.Add(new BodyInstance(core, ring, position, RandomRotation(random), BodySettings.Default));
                }

                var particles = new ParticleState[core.ParticleCapacity];
                core.Step();
                core.ReadParticles(particles);
                double initialEnergy = Energy(particles, bodies);
                double maxEnergy = initialEnergy;
                var stopwatch = new Stopwatch();
                float gpuMilliseconds = 0f;
                int gpuSamples = 0;
                const int steps = 480;
                for (int step = 2; step <= steps; step++)
                {
                    stopwatch.Start();
                    core.Step();
                    stopwatch.Stop();
                    if (float.IsFinite(core.Stats.GpuMilliseconds) && core.Stats.GpuMilliseconds > 0f)
                    {
                        gpuMilliseconds += core.Stats.GpuMilliseconds;
                        gpuSamples++;
                    }
                    if (step % 15 == 0)
                    {
                        core.ReadParticles(particles);
                        maxEnergy = Math.Max(maxEnergy, Energy(particles, bodies));
                    }
                }

                core.ReadParticles(particles);
                var ids = new int[bodies.Count];
                for (int i = 0; i < ids.Length; i++)
                    ids[i] = bodies[i].Body;
                var states = new BodyState[ids.Length];
                core.ReadBodyStates(ids, states);

                bool finite = true;
                float maxSpeed = 0f, maxDeviation = 0f;
                var positions = new List<Vector3>();
                var owners = new List<int>();
                for (int b = 0; b < bodies.Count; b++)
                {
                    for (int i = 0; i < ring.Count; i++)
                    {
                        ParticleState s = particles[bodies[b].Slots[i]];
                        finite &= float.IsFinite(s.position.x + s.position.y + s.position.z);
                        maxSpeed = Mathf.Max(maxSpeed, s.velocity.magnitude);
                        maxDeviation = Mathf.Max(maxDeviation,
                            Vector3.Distance(s.position, states[b].restToSolver.MultiplyPoint3x4(ring.Positions[i])));
                        positions.Add(s.position);
                        owners.Add(b);
                    }
                }
                float closest = ClosestPairOfDifferentBodies(positions, owners, 2f * R);
                float top = 0f;
                foreach (Vector3 p in positions)
                    top = Mathf.Max(top, p.y);

                TestContext.WriteLine($"{bodies.Count} rings, {positions.Count} particles: max speed {maxSpeed:F4} m/s, " +
                    $"rigid deviation {maxDeviation * 1000f:F3} mm, closest pair {closest / (2f * R):F3} · 2r, " +
                    $"energy max/initial {maxEnergy / initialEnergy:F5}, pile top {top:F2} m, " +
                    $"CPU {stopwatch.Elapsed.TotalMilliseconds / (steps - 1):F2} ms/step, " +
                    $"GPU {(gpuSamples > 0 ? gpuMilliseconds / gpuSamples : float.NaN):F2} ms/step");

                Assert.That(finite, Is.True, "NaN");
                Assert.That(maxSpeed, Is.LessThan(0.05f), "at rest");
                Assert.That(maxDeviation, Is.LessThan(1e-3f), "rigid");
                Assert.That(closest, Is.GreaterThanOrEqualTo(0.9f * 2f * R), "interpenetration");
                Assert.That(maxEnergy, Is.LessThanOrEqualTo(initialEnergy * 1.001), "energy gain");
            }
            finally
            {
                foreach (BodyInstance body in bodies)
                    body.Dispose();
            }
        }

        static SolverColliderShape[] Walls()
        {
            var half = new Vector3(0.1f, 1.5f, HalfWidth + 0.2f);
            return new[]
            {
                SolverColliderShape.Box(1, new Vector3(HalfWidth + 0.1f, 1.5f, 0f), Quaternion.identity, half),
                SolverColliderShape.Box(2, new Vector3(-HalfWidth - 0.1f, 1.5f, 0f), Quaternion.identity, half),
                SolverColliderShape.Box(3, new Vector3(0f, 1.5f, HalfWidth + 0.1f), Quaternion.Euler(0f, 90f, 0f), half),
                SolverColliderShape.Box(4, new Vector3(0f, 1.5f, -HalfWidth - 0.1f), Quaternion.Euler(0f, 90f, 0f), half),
            };
        }

        static double Energy(ParticleState[] particles, List<BodyInstance> bodies)
        {
            double energy = 0.0;
            foreach (BodyInstance body in bodies)
            {
                foreach (int slot in body.Slots)
                {
                    ParticleState s = particles[slot];
                    double m = 1.0 / s.inverseMass;
                    energy += m * (0.5 * s.velocity.sqrMagnitude + G * s.position.y);
                }
            }
            return energy;
        }

        // Smallest distance between particles of different bodies, found with a hash grid of cell `cell`; only pairs
        // closer than `cell` are seen, which is all that matters for the bound.
        static float ClosestPairOfDifferentBodies(List<Vector3> positions, List<int> owners, float cell)
        {
            var grid = new Dictionary<Vector3Int, List<int>>();
            for (int i = 0; i < positions.Count; i++)
            {
                Vector3Int key = Vector3Int.FloorToInt(positions[i] / cell);
                if (!grid.TryGetValue(key, out List<int> list))
                    grid[key] = list = new List<int>();
                list.Add(i);
            }
            float closest = cell;
            for (int i = 0; i < positions.Count; i++)
            {
                Vector3Int key = Vector3Int.FloorToInt(positions[i] / cell);
                for (int dz = -1; dz <= 1; dz++)
                for (int dy = -1; dy <= 1; dy++)
                for (int dx = -1; dx <= 1; dx++)
                {
                    if (!grid.TryGetValue(key + new Vector3Int(dx, dy, dz), out List<int> list))
                        continue;
                    foreach (int j in list)
                    {
                        if (j > i && owners[j] != owners[i])
                            closest = Mathf.Min(closest, Vector3.Distance(positions[i], positions[j]));
                    }
                }
            }
            return closest;
        }

        static Quaternion RandomRotation(System.Random random)
        {
            double u1 = random.NextDouble(), u2 = random.NextDouble(), u3 = random.NextDouble();
            double a = Math.Sqrt(1.0 - u1), b = Math.Sqrt(u1);
            return new Quaternion((float)(a * Math.Sin(2.0 * Math.PI * u2)), (float)(a * Math.Cos(2.0 * Math.PI * u2)),
                (float)(b * Math.Sin(2.0 * Math.PI * u3)), (float)(b * Math.Cos(2.0 * Math.PI * u3)));
        }
    }
}
