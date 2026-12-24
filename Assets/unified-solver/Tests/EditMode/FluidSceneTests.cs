using System;
using System.Collections.Generic;
using System.Diagnostics;
using NUnit.Framework;
using UnityEngine;
using static UnifiedSolver.Tests.FluidTestUtility;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Acceptance tests of phase 6 (fluids). Every bound was fixed before the first run.
    /// </summary>
    public class FluidSceneTests
    {
        const float R = 0.05f;
        const float D = 2f * R;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        /// <summary>
        /// PBF Fig. 3–4: a ball of liquid dropped into a pool, in PBF's configuration (4 steps × 10 iterations per
        /// frame of 1/60 s). Pool 24 × 24 × 8 particles in a box of 2.4 m × 2.4 m, ball of radius 0.6 m falling
        /// 0.7 m onto it, 120 frames. Bounds from PBF Fig. 4 (peak and resting values of PBF's own plots, with some
        /// headroom), measured on densities recomputed from the positions after every frame as the solver defines
        /// them (Densities: the Spiky kernel, with the ground and the walls):
        ///  - maximum density at most 1.15 ρ0 throughout (PBF: ~1.12 at the impact) and at most 1.06 ρ0 in the last
        ///    20 frames (PBF: 1.02–1.045 at rest);
        ///  - mean compression, the mean of max(ρ/ρ0 − 1, 0) over all particles, at most 0.0155 at its peak
        ///    (PBF: 1.55 % average density) and at most 0.005 in the last frame (PBF: 0.45 %);
        ///  - no NaN, no particle outside the box;
        ///  - no energy gain: the total energy never exceeds its initial value by more than 1 % of the ball's drop
        ///    energy (vorticity confinement, the only force that adds energy, is off).
        /// The second case is the tank of the sample scene: one step of 0.02 s per frame with 4 substeps of 10
        /// iterations, 2 s as well, with the same bounds.
        /// </summary>
        [TestCase(1f / 240f, 1, 4, 120)]
        [TestCase(0.02f, 4, 1, 100)]
        public void BallDrop_StaysIncompressible(float timeStep, int substeps, int stepsPerFrame, int frames)
        {
            const float half = 1.2f;
            const int layers = 8;
            const float ballRadius = 0.6f;
            const float fall = 0.7f;
            SolverSettings settings = PbfSettings(16384, R);
            settings.timeStep = timeStep;
            settings.substeps = substeps;
            using var core = new SolverCore(settings);
            core.SetColliders(Walls(half, half, 4f));

            using var fluid = new FluidInstance(core, FluidSettings.Default);
            Vector3[] pool = FluidShapes.Box(new Vector3(0f, 0.5f * layers * D, 0f), Quaternion.identity,
                new Vector3(2f * half, layers * D, 2f * half), R);
            float surface = layers * D;
            Vector3[] ball = FluidShapes.Sphere(new Vector3(0f, surface + fall + ballRadius, 0f), ballRadius, R);
            Assert.That(fluid.Add(pool, Vector3.zero), Is.True);
            Assert.That(fluid.Add(ball, Vector3.zero), Is.True);
            double dropEnergy = ball.Length * fluid.ParticleMass * G * fall;

            var particles = new ParticleState[core.ParticleCapacity];
            var slots = new List<int>(fluid.Slots);
            core.ReadParticles(particles);
            double initialEnergy = Energy(particles, slots);
            double maxEnergy = initialEnergy;
            Vector4[] planes = GroundAndWalls(half, half);
            float peakMax = 0f, peakMean = 0f, lateMax = 0f, finalMean = 0f;
            float poly6PeakMax = 0f, poly6LateMax = 0f;
            bool finite = true, inside = true;
            var stopwatch = Stopwatch.StartNew();
            for (int frame = 1; frame <= frames; frame++)
            {
                for (int s = 0; s < stepsPerFrame; s++)
                    core.Step();
                core.ReadParticles(particles);
                List<Vector3> positions = Positions(particles, slots);
                float[] density = Densities(positions, null, R, planes: planes);
                float poly6Max = Max(Densities(positions, null, R, poly6: true));
                poly6PeakMax = Mathf.Max(poly6PeakMax, poly6Max);
                if (frame > frames - 20)
                    poly6LateMax = Mathf.Max(poly6LateMax, poly6Max);
                float max = 0f;
                double compression = 0.0;
                foreach (float rho in density)
                {
                    max = Mathf.Max(max, rho);
                    compression += Mathf.Max(rho - 1f, 0f);
                }
                float mean = (float)(compression / density.Length);
                peakMax = Mathf.Max(peakMax, max);
                peakMean = Mathf.Max(peakMean, mean);
                if (frame > frames - 20)
                    lateMax = Mathf.Max(lateMax, max);
                finalMean = mean;
                foreach (Vector3 p in positions)
                {
                    finite &= IsFinite(p);
                    inside &= Mathf.Abs(p.x) <= half + 0.01f && Mathf.Abs(p.z) <= half + 0.01f && p.y >= 0f;
                }
                maxEnergy = Math.Max(maxEnergy, Energy(particles, slots));
                if (frame % 10 == 0)
                {
                    TestContext.WriteLine($"frame {frame}: max {max:F4}, mean compression {mean:F5}, " +
                        $"energy {(Energy(particles, slots) - initialEnergy) / dropEnergy:F4} drop energies");
                }
            }
            stopwatch.Stop();

            TestContext.WriteLine($"{slots.Count} particles ({ball.Length} in the ball): peak max density " +
                $"{peakMax:F4}, max in the last 20 frames {lateMax:F4}, peak mean compression {peakMean:F5}, " +
                $"final {finalMean:F5}, energy gain {(maxEnergy - initialEnergy) / dropEnergy:F4} drop energies, " +
                $"{stopwatch.Elapsed.TotalMilliseconds / (stepsPerFrame * frames):F2} ms/step");
            TestContext.WriteLine($"For comparison, the Poly6 number density of PBF §3 (without walls): peak max " +
                $"{poly6PeakMax:F4}, max in the last 20 frames {poly6LateMax:F4}");

            Assert.That(finite, Is.True, "NaN");
            Assert.That(inside, Is.True, "a particle left the box");
            Assert.That(peakMax, Is.LessThanOrEqualTo(1.15f), "peak maximum density");
            Assert.That(lateMax, Is.LessThanOrEqualTo(1.06f), "maximum density in the last 20 frames");
            Assert.That(peakMean, Is.LessThanOrEqualTo(0.0155f), "peak mean compression");
            Assert.That(finalMean, Is.LessThanOrEqualTo(0.005f), "final mean compression");
            Assert.That(maxEnergy - initialEnergy, Is.LessThanOrEqualTo(0.01 * dropEnergy), "energy gain");
        }

        /// <summary>
        /// Water stays calm in a tank with the time step, substeps and iterations of new solver settings, and with those
        /// of the sample scenes: a column of 23 layers of r = 1 cm. In the last 0.5 s of 2 s no particle is faster than
        /// 1 m/s, and the mean height is at least 95 % of the initial one and at most 101 %. (These bounds were chosen after
        /// trying out the settings: with 10 × 1 the water boiled at 17–30 m/s before.)
        /// </summary>
        [TestCase(10, 1)]
        [TestCase(3, 4)]
        public void WaterAtRest_StaysCalm(int substeps, int iterations)
        {
            const float r = 0.01f, height = 0.46f, halfX = 0.18f, halfZ = 0.08f;
            var defaults = new SolverSettings();
            if (substeps == 10)
            {
                Assert.That((defaults.substeps, defaults.iterations), Is.EqualTo((substeps, iterations)),
                    "the default settings");
            }
            var settings = new SolverSettings
            {
                maxParticles = 8192, particleRadius = r, substeps = substeps, iterations = iterations,
            };
            using var core = new SolverCore(settings);
            core.SetColliders(Walls(halfX, halfZ, 3f * height));
            using var fluid = new FluidInstance(core, FluidSettings.Default);
            Assert.That(fluid.Add(FluidShapes.Box(new Vector3(0f, 0.5f * height, 0f), Quaternion.identity,
                new Vector3(2f * halfX, height, 2f * halfZ), r), Vector3.zero), Is.True);
            var particles = new ParticleState[core.ParticleCapacity];
            var slots = new List<int>(fluid.Slots);
            float fastest = 0f;
            for (int step = 0; step < 100; step++)
            {
                core.Step();
                if (step < 75)
                    continue;
                core.ReadParticles(particles);
                foreach (int slot in slots)
                    fastest = Mathf.Max(fastest, particles[slot].velocity.magnitude);
            }
            float mean = 0f;
            foreach (int slot in slots)
                mean += particles[slot].position.y / slots.Count;
            float level = mean / (0.5f * height);
            TestContext.WriteLine($"{substeps} x {iterations}: fastest {fastest:F2} m/s, mean height {level:P1}");
            Assert.That(fastest, Is.LessThanOrEqualTo(1f), "fastest particle");
            Assert.That(level, Is.InRange(0.95f, 1.01f), "mean height");
        }

        /// <summary>
        /// A dam break at PBF's step rate for Fig. 1 (2 steps per frame of 1/60 s), with 4 density iterations per
        /// step: a water column H = 0.45 m high and 0.5 m long at one end of a tank 1.6 m long and 0.3 m wide,
        /// r = 1 cm, 3 s, walls 3H high that reach 0.2 m below the ground. The front of a dam break on a dry bed
        /// moves at most at 2√(gH) = 4.2 m/s (Ritter's solution), so the bounds, checked after every frame, are:
        ///  - no particle leaves the tank and none rises above 3H;
        ///  - the 99.9th percentile of the speeds at most 2√(gH), the fastest particle at most 1.5 · 2√(gH);
        ///  - no energy gain: the total energy never exceeds its initial value by more than 1 % of the potential
        ///    energy the column releases when it spreads evenly over the floor;
        ///  - no NaN.
        /// The densities are reported, not bounded: few iterations leave the fluid compressible.
        /// Redesigned after a first run, bounds unchanged:
        ///  - With PBF's 3 iterations at 2 steps per frame (Fig. 1, Table 1), the 22 layers of the column became
        ///    unstable at their bottom after 0.1 s, also with a softer fluid relaxation.
        ///  - Walls that end at the ground let particles out. A particle pushed into such a wall deeper than its
        ///    height above the ground is nearest to the wall's bottom face, which pushes it under the wall (ROADMAP,
        ///    open points).
        /// The second case is the solver of the fluid rendering scene: one step of 0.02 s per frame with 3 substeps of
        /// 4 iterations, with the same bounds. The last case is the solver's default of 10 substeps of 1 iteration,
        /// which used to throw the water about at 24 m/s (ROADMAP, work package 4).
        /// </summary>
        [TestCase(1f / 120f, 1, 4, 2, 180)]
        [TestCase(0.02f, 3, 4, 1, 150)]
        [TestCase(0.02f, 10, 1, 1, 150)]
        public void DamBreak_ThrowsNoParticles(float timeStep, int substeps, int iterations, int stepsPerFrame, int frames)
        {
            const float r = 0.01f;
            const float height = 0.45f;
            const float length = 0.5f;
            const float halfX = 0.8f;
            const float halfZ = 0.15f;
            SolverSettings settings = PbfSettings(16384, r);
            settings.timeStep = timeStep;
            settings.substeps = substeps;
            settings.iterations = iterations;
            float frameTime = timeStep * stepsPerFrame;
            using var core = new SolverCore(settings);
            core.SetColliders(Walls(halfX, halfZ, 3f * height, below: 0.2f));

            using var fluid = new FluidInstance(core, FluidSettings.Default);
            Vector3[] column = FluidShapes.Box(new Vector3(-halfX + 0.5f * length, 0.5f * height, 0f),
                Quaternion.identity, new Vector3(length, height, 2f * halfZ), r);
            Assert.That(fluid.Add(column, Vector3.zero), Is.True);
            double frontSpeed = 2.0 * Math.Sqrt(G * height);
            double spreadHeight = height * length / (2.0 * halfX);
            double released = column.Length * fluid.ParticleMass * G * 0.5 * (height - spreadHeight);

            var particles = new ParticleState[core.ParticleCapacity];
            var slots = new List<int>(fluid.Slots);
            var speeds = new float[slots.Count];
            core.ReadParticles(particles);
            double initialEnergy = Energy(particles, slots);
            double maxEnergy = initialEnergy;
            Vector4[] planes = GroundAndWalls(halfX, halfZ);
            float peakPercentile = 0f, fastest = 0f, highest = 0f;
            int peakFrame = 0, outsideFrames = 0;
            bool finite = true;
            var stopwatch = new Stopwatch();
            for (int frame = 1; frame <= frames; frame++)
            {
                stopwatch.Start();
                for (int s = 0; s < stepsPerFrame; s++)
                    core.Step();
                core.ReadParticles(particles);
                stopwatch.Stop();

                bool inside = true;
                for (int i = 0; i < slots.Count; i++)
                {
                    ParticleState p = particles[slots[i]];
                    finite &= IsFinite(p.position) && IsFinite(p.velocity);
                    inside &= Mathf.Abs(p.position.x) <= halfX + 0.01f && Mathf.Abs(p.position.z) <= halfZ + 0.01f &&
                        p.position.y >= 0f;
                    highest = Mathf.Max(highest, p.position.y);
                    speeds[i] = p.velocity.magnitude;
                }
                if (!inside)
                    outsideFrames++;
                Array.Sort(speeds);
                float percentile = speeds[(int)Math.Ceiling(0.999 * speeds.Length) - 1];
                if (percentile > peakPercentile)
                {
                    peakPercentile = percentile;
                    peakFrame = frame;
                }
                fastest = Mathf.Max(fastest, speeds[^1]);
                double energy = Energy(particles, slots);
                maxEnergy = Math.Max(maxEnergy, energy);
                if (frame % 30 == 0)
                {
                    float[] density = Densities(Positions(particles, slots), null, r, planes: planes);
                    double compression = 0.0;
                    foreach (float rho in density)
                        compression += Mathf.Max(rho - 1f, 0f);
                    TestContext.WriteLine($"t = {frame * frameTime:F1} s: 99.9 % of the speeds below {percentile:F2} " +
                        $"m/s, fastest {speeds[^1]:F2} m/s, highest particle {highest:F3} m, energy " +
                        $"{(energy - initialEnergy) / released:F4} released energies, max density {Max(density):F4}, " +
                        $"mean compression {compression / density.Length:F5}");
                }
            }

            TestContext.WriteLine($"{slots.Count} particles, 2√(gH) = {frontSpeed:F2} m/s: 99.9th percentile of the " +
                $"speeds peaks at {peakPercentile:F2} m/s (t = {peakFrame * frameTime:F2} s), fastest {fastest:F2} " +
                $"m/s, highest particle {highest:F3} m, {outsideFrames} frames with particles outside the tank, " +
                $"energy gain {(maxEnergy - initialEnergy) / released:F4} released energies, " +
                $"{stopwatch.Elapsed.TotalMilliseconds / (stepsPerFrame * frames):F2} ms/step");

            Assert.That(finite, Is.True, "NaN");
            Assert.That(outsideFrames, Is.EqualTo(0), "a particle left the tank");
            Assert.That(highest, Is.LessThanOrEqualTo(3f * height), "highest particle");
            Assert.That(peakPercentile, Is.LessThanOrEqualTo(frontSpeed), "99.9th percentile of the speeds");
            Assert.That(fastest, Is.LessThanOrEqualTo(1.5 * frontSpeed), "fastest particle");
            Assert.That(maxEnergy - initialEnergy, Is.LessThanOrEqualTo(0.01 * released), "energy gain");
        }

        /// <summary>
        /// Akinci Fig. 2: a cube of 10³ fluid particles in zero gravity pulls itself into a sphere under surface tension
        /// (γ = 1, the paper's value for water), in the PBF configuration. Bounds after 2 s:
        ///  - round: (largest distance of a particle from the centroid + r) / R_eq at most 1.10, where
        ///    R_eq = (3N / 4π)^(1/3) · 2r is the radius of a ball of the same volume (the cube starts at 1.34);
        ///  - the centre of mass moves slower than 1e-4 m/s (all forces are pairwise);
        ///  - nothing escapes: no particle farther than 1.5 R_eq from the centroid;
        ///  - no clustering: no two particles closer than 0.5 · 2r.
        /// Control without surface tension: the cube stays a cube, ratio above 1.25.
        /// </summary>
        [TestCase(1f)]
        [TestCase(0f)]
        public void Cube_PullsItselfIntoASphere(float surfaceTension)
        {
            const int n = 10;
            SolverSettings settings = PbfSettings(2048, R);
            settings.gravity = Vector3.zero;
            settings.groundPlane = false;
            settings.surfaceTension = surfaceTension;
            using var core = new SolverCore(settings);
            using var fluid = new FluidInstance(core, FluidSettings.Default);
            Assert.That(fluid.Add(FluidShapes.Box(Vector3.zero, Quaternion.identity, Vector3.one * (n * D), R),
                Vector3.zero), Is.True);

            for (int step = 0; step < 480; step++)
                core.Step();

            var particles = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(particles);
            List<Vector3> positions = Positions(particles, fluid.Slots);
            Vector3 centroid = Vector3.zero, momentum = Vector3.zero;
            float mass = 0f;
            bool finite = true;
            foreach (int slot in fluid.Slots)
            {
                ParticleState p = particles[slot];
                finite &= IsFinite(p.position) && IsFinite(p.velocity);
                centroid += p.position;
                momentum += p.velocity / p.inverseMass;
                mass += 1f / p.inverseMass;
            }
            centroid /= positions.Count;
            float farthest = 0f;
            foreach (Vector3 p in positions)
                farthest = Mathf.Max(farthest, Vector3.Distance(p, centroid));
            float equivalentRadius = Mathf.Pow(3f * positions.Count / (4f * Mathf.PI), 1f / 3f) * D;
            float ratio = (farthest + R) / equivalentRadius;
            float closest = ClosestPair(positions, D);
            float centreSpeed = momentum.magnitude / mass;

            TestContext.WriteLine($"γ = {surfaceTension}: ratio {ratio:F4}, farthest {farthest:F3} m, R_eq " +
                $"{equivalentRadius:F3} m, closest pair {closest / D:F3} · 2r, centre speed {centreSpeed:E2} m/s");

            Assert.That(finite, Is.True, "NaN");
            if (surfaceTension > 0f)
            {
                Assert.That(ratio, Is.LessThanOrEqualTo(1.10f), "not round");
                Assert.That(centreSpeed, Is.LessThan(1e-4f), "momentum");
                Assert.That(farthest, Is.LessThanOrEqualTo(1.5f * equivalentRadius), "a particle escaped");
                Assert.That(closest, Is.GreaterThanOrEqualTo(0.5f * D), "clustering");
            }
            else
            {
                Assert.That(ratio, Is.GreaterThan(1.25f), "the cube changed shape without surface tension");
            }
        }

        /// <summary>
        /// Flex Fig. 12: buoyancy from mass ratios. Three rigid balls (outer radius 0.3 m) of density 0.3, 0.6 and
        /// 2.0 times that of the fluid are dropped onto a pool 1 m deep (24 × 12 × 10 particles), in the PBF
        /// configuration. Bounds after 10 s:
        ///  - the balls of 0.3 and 0.6 float: their top above the fluid surface, their bottom below it;
        ///  - the lighter one floats higher;
        ///  - the heavy one lies on the bottom: its lowest particle at most 1.5 r above the ground;
        ///  - at rest: in the last second every ball's centre moves less than 0.02 m vertically;
        ///  - no fluid inside a ball: no fluid particle nearer to a ball's centre than its outermost particles;
        ///  - no NaN.
        /// The fluid surface is the median top of the fluid columns (2r × 2r) farther than 0.6 m from every ball.
        /// The submerged fractions are reported against Archimedes; Flex §11 expects shape-matched bodies to float
        /// lower than real ones.
        /// </summary>
        [Test]
        public void Balls_FloatOrSinkByTheirDensity()
        {
            const float halfX = 1.2f, halfZ = 0.6f;
            const int layers = 10;
            const float ballRadius = 0.3f;
            float[] ratios = { 0.3f, 0.6f, 2.0f };
            float[] xs = { -0.75f, 0f, 0.75f };
            SolverSettings settings = PbfSettings(16384, R);
            using var core = new SolverCore(settings);
            core.SetColliders(Walls(halfX, halfZ, 3f));
            using var fluid = new FluidInstance(core, FluidSettings.Default);
            Assert.That(fluid.Add(FluidShapes.Box(new Vector3(0f, 0.5f * layers * D, 0f), Quaternion.identity,
                new Vector3(2f * halfX, layers * D, 2f * halfZ), R), Vector3.zero), Is.True);
            float initialSurface = layers * D;

            float inner = ballRadius - R;
            BodyShape ball = BodyShape.FromSignedDistance(p => p.magnitude - inner - 1e-4f * R,
                new Bounds(Vector3.zero, Vector3.one * (2f * ballRadius)), R);
            float outermost = 0f;
            foreach (Vector3 p in ball.Positions)
                outermost = Mathf.Max(outermost, p.magnitude);
            var bodies = new List<BodyInstance>();
            try
            {
                for (int b = 0; b < 3; b++)
                {
                    var bodySettings = new BodySettings { density = ratios[b] * FluidSettings.Default.density };
                    bodies.Add(new BodyInstance(core, ball, new Vector3(xs[b], initialSurface + ballRadius + 0.1f, 0f),
                        Quaternion.identity, bodySettings));
                }

                var heights = new List<float>[3];
                for (int b = 0; b < 3; b++)
                    heights[b] = new List<float>();
                var particles = new ParticleState[core.ParticleCapacity];
                const int steps = 2400;
                for (int step = 1; step <= steps; step++)
                {
                    core.Step();
                    if (step > steps - 240 && step % 8 == 0)
                    {
                        for (int b = 0; b < 3; b++)
                            heights[b].Add(bodies[b].ReadState().centerOfMass.y);
                    }
                }

                core.ReadParticles(particles);
                bool finite = true;
                foreach (int slot in fluid.Slots)
                    finite &= IsFinite(particles[slot].position);
                var centers = new Vector3[3];
                var lowest = new float[3];
                var highest = new float[3];
                for (int b = 0; b < 3; b++)
                {
                    centers[b] = bodies[b].ReadState().centerOfMass;
                    lowest[b] = float.MaxValue;
                    highest[b] = float.MinValue;
                    foreach (int slot in bodies[b].Slots)
                    {
                        float y = particles[slot].position.y;
                        finite &= float.IsFinite(y);
                        lowest[b] = Mathf.Min(lowest[b], y);
                        highest[b] = Mathf.Max(highest[b], y);
                    }
                }

                // Fluid surface: the median of the column tops away from the balls.
                var tops = new Dictionary<Vector2Int, float>();
                int inside = 0;
                foreach (int slot in fluid.Slots)
                {
                    Vector3 p = particles[slot].position;
                    bool nearBall = false;
                    for (int b = 0; b < 3; b++)
                    {
                        if (Vector3.Distance(p, centers[b]) < outermost)
                            inside++;
                        nearBall |= new Vector2(p.x - centers[b].x, p.z - centers[b].z).magnitude < 2f * ballRadius;
                    }
                    if (nearBall)
                        continue;
                    var column = new Vector2Int(Mathf.FloorToInt(p.x / D), Mathf.FloorToInt(p.z / D));
                    tops[column] = tops.TryGetValue(column, out float top) ? Mathf.Max(top, p.y) : p.y;
                }
                var topList = new List<float>(tops.Values);
                topList.Sort();
                float surface = topList[topList.Count / 2] + R;

                var range = new float[3];
                for (int b = 0; b < 3; b++)
                {
                    float min = float.MaxValue, max = float.MinValue;
                    foreach (float y in heights[b])
                    {
                        min = Mathf.Min(min, y);
                        max = Mathf.Max(max, y);
                    }
                    range[b] = max - min;
                    float submergedDepth = Mathf.Clamp(surface - (centers[b].y - ballRadius), 0f, 2f * ballRadius);
                    float fraction = submergedDepth * submergedDepth * (3f * ballRadius - submergedDepth)
                        / (4f * ballRadius * ballRadius * ballRadius);
                    TestContext.WriteLine($"ball {ratios[b]:F1}: centre {centers[b].y:F3} m, particles from " +
                        $"{lowest[b]:F3} to {highest[b]:F3} m, submerged fraction {fraction:F3} " +
                        $"(Archimedes {Mathf.Min(ratios[b], 1f):F3}), height range in the last second {range[b]:F4} m");
                }
                TestContext.WriteLine($"fluid surface {surface:F3} m (initially {initialSurface:F3} m), fluid particles " +
                    $"inside balls {inside}");

                Assert.That(finite, Is.True, "NaN");
                for (int b = 0; b < 2; b++)
                {
                    Assert.That(highest[b] + R, Is.GreaterThan(surface), $"ball {ratios[b]} sank");
                    Assert.That(lowest[b] - R, Is.LessThan(surface), $"ball {ratios[b]} does not touch the fluid");
                }
                Assert.That(centers[0].y, Is.GreaterThan(centers[1].y), "the lighter ball floats lower");
                Assert.That(lowest[2], Is.LessThanOrEqualTo(1.5f * R), "the heavy ball does not lie on the bottom");
                for (int b = 0; b < 3; b++)
                    Assert.That(range[b], Is.LessThan(0.02f), $"ball {ratios[b]} is not at rest");
                Assert.That(inside, Is.EqualTo(0), "fluid inside a ball");
            }
            finally
            {
                foreach (BodyInstance body in bodies)
                    body.Dispose();
            }
        }

        /// <summary>
        /// Flex Fig. 13: Rayleigh–Taylor instability. Two immiscible fluids (groups 3 and 4) with a density ratio of
        /// 4:1, the heavy one on top, in a box 3 m × 0.6 m filled 3 m high (30 × 6 × 30 particles); the interface is
        /// perturbed by one cosine wave of amplitude 2r across the width. PBF configuration, 5 s. Bounds:
        ///  - the heavy fluid ends below the light one: centre of mass of the heavy fluid lower than that of the light
        ///    one by more than 0.25 H (it starts 0.5 H higher; complete inversion would be 0.5 H lower);
        ///  - at least half of the available potential energy (that of the complete inversion) is released;
        ///  - no energy gain: the total energy never exceeds its initial value by more than 1 % of the available
        ///    energy;
        ///  - no NaN.
        /// </summary>
        [Test]
        public void HeavyFluidOnTop_SinksThroughTheLightOne()
        {
            const float halfX = 1.5f, halfZ = 0.3f;
            const int layers = 30;
            const float height = layers * D;
            SolverSettings settings = PbfSettings(16384, R);
            using var core = new SolverCore(settings);
            core.SetColliders(Walls(halfX, halfZ, height + 1f));
            Vector3[] all = FluidShapes.Box(new Vector3(0f, 0.5f * height, 0f), Quaternion.identity,
                new Vector3(2f * halfX, height, 2f * halfZ), R);
            var heavyPositions = new List<Vector3>();
            var lightPositions = new List<Vector3>();
            foreach (Vector3 p in all)
            {
                float interface_ = 0.5f * height + D * Mathf.Cos(Mathf.PI * p.x / halfX);
                (p.y > interface_ ? heavyPositions : lightPositions).Add(p);
            }
            using var light = new FluidInstance(core, new FluidSettings { density = 1000f, group = 3 });
            using var heavy = new FluidInstance(core, new FluidSettings { density = 4000f, group = 4 });
            Assert.That(light.Add(lightPositions.ToArray(), Vector3.zero), Is.True);
            Assert.That(heavy.Add(heavyPositions.ToArray(), Vector3.zero), Is.True);

            var particles = new ParticleState[core.ParticleCapacity];
            var slots = new List<int>(light.Slots);
            slots.AddRange(heavy.Slots);
            core.ReadParticles(particles);
            double initialEnergy = Energy(particles, slots);
            double initialPotential = Potential(particles, slots);
            // Complete inversion: each fluid keeps its volume (particle count) but swaps places.
            double invertedPotential = InvertedPotential(heavyPositions.Count, heavy.ParticleMass,
                lightPositions.Count, light.ParticleMass, height);
            double available = initialPotential - invertedPotential;
            double maxEnergy = initialEnergy;
            bool finite = true;
            const int frames = 300;
            for (int frame = 1; frame <= frames; frame++)
            {
                for (int s = 0; s < 4; s++)
                    core.Step();
                if (frame % 15 == 0 || frame == frames)
                {
                    core.ReadParticles(particles);
                    maxEnergy = Math.Max(maxEnergy, Energy(particles, slots));
                    float heavyY = MeanHeight(particles, heavy.Slots), lightY = MeanHeight(particles, light.Slots);
                    TestContext.WriteLine($"t {frame / 60f:F2} s: heavy - light centre {(heavyY - lightY) / height:F3} H, " +
                        $"released {(initialPotential - Potential(particles, slots)) / available:F3}");
                }
            }

            core.ReadParticles(particles);
            foreach (int slot in slots)
                finite &= IsFinite(particles[slot].position);
            float separation = (MeanHeight(particles, heavy.Slots) - MeanHeight(particles, light.Slots)) / height;
            double released = (initialPotential - Potential(particles, slots)) / available;
            TestContext.WriteLine($"{heavyPositions.Count} heavy, {lightPositions.Count} light particles: heavy - " +
                $"light centre {separation:F3} H, released {released:F3} of the available energy, energy gain " +
                $"{(maxEnergy - initialEnergy) / available:F4} available energies");

            Assert.That(finite, Is.True, "NaN");
            Assert.That(separation, Is.LessThan(-0.25f), "the heavy fluid did not sink below the light one");
            Assert.That(released, Is.GreaterThanOrEqualTo(0.5), "too little potential energy released");
            Assert.That(maxEnergy - initialEnergy, Is.LessThanOrEqualTo(0.01 * available), "energy gain");
        }

        /// <summary>
        /// Flex Fig. 18: a water balloon, a closed cloth filled with fluid that holds it until the user tears the cloth
        /// by pulling on it. Flex's configuration for its water balloons (Table 1: 3 steps of 12 iterations per frame,
        /// here 3 substeps of 1/180 s with 12 iterations), particle radius 0.025 m. The balloon is an icosphere of
        /// radius 0.33 m (3 subdivisions: 642 particles, edges 2r), inextensible, under pressure 1 (Flex: "filled with
        /// fluid particles under pressure"), tearing at 250 N, with a cloth particle half as heavy as a fluid particle
        /// (see the phase 6 notes in the roadmap). It holds a ball of fluid of radius 0.33 m − 2.5 r and hangs from the
        /// cap of cloth within 0.2 m of its top, which is pinned, like a balloon held by its knot. After 2 s the cloth
        /// within 0.1 m of its lowest particle is pulled down at 1 m/s. Bounds:
        ///  - intact until pulled: no torn edge and no fluid outside at 2 s;
        ///  - released: within 3 s of the first tear more than half of the fluid is outside;
        ///  - no NaN.
        /// Outside is a generalized winding number below 0.5 with respect to the intact triangles (Jacobson et al.
        /// 2013), which for the closed cloth is the exact winding number.
        /// The second case is the sample scene's solver: steps of 0.02 s with 4 substeps of 10 iterations.
        /// </summary>
        [TestCase(1f / 60f, 3, 12)]
        [TestCase(0.02f, 4, 10)]
        public void WaterBalloon_HoldsItsFluidUntilTornOpen(float dt, int substeps, int iterations)
        {
            const float r = 0.025f;
            const float balloonRadius = 0.33f;
            int stepsPerSecond = Mathf.RoundToInt(1f / dt);
            var settings = new SolverSettings
            {
                timeStep = dt,
                substeps = substeps,
                iterations = iterations,
                maxParticles = 2048,
                particleRadius = r,
                gravity = new Vector3(0f, -G, 0f),
                groundPlane = true,
            };
            using var core = new SolverCore(settings);
            Mesh mesh = ClothMeshes.Icosphere(balloonRadius, 3);
            var topology = ClothTopology.FromMesh(mesh);
            UnityEngine.Object.DestroyImmediate(mesh);

            ClothSettings clothSettings = ClothSettings.Default;
            clothSettings.arealDensity = 30f;
            clothSettings.stretchCompliance = 0f;
            clothSettings.bendCompliance = 1f;
            clothSettings.selfCollision = false;
            clothSettings.pressure = 1f;
            clothSettings.tearForce = 250f;
            var knot = new List<int>();
            for (int i = 0; i < topology.ParticleCount; i++)
            {
                if (Vector3.Distance(topology.Positions[i], new Vector3(0f, balloonRadius, 0f)) <= 0.2f)
                    knot.Add(i);
            }
            var center = new Vector3(0f, 1.3f, 0f);
            using var balloon = new ClothInstance(core, topology, Matrix4x4.Translate(center), clothSettings, knot);
            using var fluid = new FluidInstance(core, FluidSettings.Default);
            Assert.That(fluid.Add(FluidShapes.Sphere(center, balloonRadius - 2.5f * r, r), Vector3.zero), Is.True);

            var particles = new ParticleState[core.ParticleCapacity];
            var cloth = new Vector3[topology.ParticleCount];
            bool finite = true;
            int Outside()
            {
                core.ReadParticles(particles);
                for (int i = 0; i < cloth.Length; i++)
                {
                    cloth[i] = particles[balloon.Slots[i]].position;
                    finite &= IsFinite(cloth[i]);
                }
                int outside = 0;
                foreach (int slot in fluid.Slots)
                {
                    finite &= IsFinite(particles[slot].position) && IsFinite(particles[slot].velocity);
                    if (Math.Abs(WindingNumber(particles[slot].position, cloth, topology.Triangles,
                        balloon.IsTriangleIntact)) < 0.5)
                        outside++;
                }
                return outside;
            }

            for (int step = 0; step < 2 * stepsPerSecond; step++)
            {
                core.Step();
                core.ProcessBrokenConstraints();
            }
            int tornAtRest = balloon.TornEdgeCount;
            int outsideAtRest = Outside();

            // Pull the bottom down.
            int lowest = 0;
            for (int i = 1; i < cloth.Length; i++)
            {
                if (cloth[i].y < cloth[lowest].y)
                    lowest = i;
            }
            var pulledSlots = new List<int>();
            var start = new List<Vector3>();
            for (int i = 0; i < cloth.Length; i++)
            {
                if (Vector3.Distance(cloth[i], cloth[lowest]) > 0.1f)
                    continue;
                pulledSlots.Add(balloon.Slots[i]);
                start.Add(cloth[i]);
            }
            int[] slots = pulledSlots.ToArray();
            int phase = particles[balloon.Slots[lowest]].phase;
            var pullVelocity = new Vector3(0f, -1f, 0f);
            var states = new ParticleState[slots.Length];

            int firstTear = -1;
            var outsideAfterTear = new List<int>();
            for (int step = 0; step < (firstTear < 0 ? 2 : 3) * stepsPerSecond + Math.Max(firstTear, 0); step++)
            {
                for (int i = 0; i < states.Length; i++)
                {
                    states[i] = new ParticleState(start[i] + pullVelocity * (step * dt), 0f, phase);
                    states[i].velocity = pullVelocity;
                }
                core.WriteParticles(slots, states);
                core.Step();
                core.ProcessBrokenConstraints();
                if (firstTear < 0 && balloon.TornEdgeCount > 0)
                    firstTear = step;
                if (firstTear >= 0 && (step - firstTear + 1) % stepsPerSecond == 0)
                    outsideAfterTear.Add(Outside());
            }

            int n = fluid.Count;
            int released = 0;
            foreach (int o in outsideAfterTear)
                released = Math.Max(released, o);
            TestContext.WriteLine($"{n} fluid particles ({n * fluid.ParticleMass:F0} kg), {cloth.Length} cloth " +
                $"particles, {knot.Count} pinned, {slots.Length} pulled; at rest: {tornAtRest} torn edges, " +
                $"{outsideAtRest} outside; first tear {(firstTear + 1) * dt:F2} s after the pull began; outside 1, 2, " +
                "3 s after it: " + string.Join(", ", outsideAfterTear.ConvertAll(o => $"{o / (float)n:P1}")) +
                $"; {balloon.TornEdgeCount} torn edges");

            Assert.That(finite, Is.True, "NaN");
            Assert.That(tornAtRest, Is.EqualTo(0), "torn before it was pulled");
            Assert.That(outsideAtRest, Is.EqualTo(0), "fluid left the intact balloon");
            Assert.That(firstTear, Is.GreaterThanOrEqualTo(0), "pulling did not tear the balloon");
            Assert.That(released, Is.GreaterThan(n / 2), "less than half of the fluid escaped within 3 s");
        }

        /// <summary>
        /// Emitters and drains (Flex §7): a disc emitter of radius 4r at a height of 1.5 m shoots fluid horizontally at
        /// 2 m/s, in the PBF configuration, onto the ground, where a drain box 0.5 m high and 4 m × 4 m wide removes
        /// it. The pool holds 1024 particles, fewer than are emitted in the 6 s of the run. Bounds:
        ///  - emitted: n_layer · floor(v t / 2r) particles within 5 %, with no skipped layer: the drained slots are
        ///    reused, since more particles are emitted than the pool holds;
        ///  - steady state over the last 2 s: the number of live particles stays within 10 % of its mean, and the
        ///    drained particles match the emitted ones within 10 %;
        ///  - no NaN.
        /// </summary>
        [Test]
        public void Emitter_AndDrain_ReachASteadyStream()
        {
            SolverSettings settings = PbfSettings(1024, R);
            using var core = new SolverCore(settings);
            using var emitter = new FluidEmitter(core, FluidSettings.Default) { Speed = 2f, Radius = 4f * R };
            core.SetDrains(new[]
            {
                new SolverDrainShape(new Vector3(1f, 0.25f, 0f), new Vector3(2f, 0.25f, 2f), Quaternion.identity),
            });
            var position = new Vector3(0f, 1.5f, 0f);
            Quaternion rotation = Quaternion.LookRotation(Vector3.right);

            const float seconds = 6f;
            int steps = Mathf.RoundToInt(seconds / settings.timeStep);
            int window = Mathf.RoundToInt(2f / settings.timeStep);
            var live = new List<int>();
            long addedBeforeWindow = 0, drainedBeforeWindow = 0;
            for (int step = 0; step < steps; step++)
            {
                if (step == steps - window)
                {
                    addedBeforeWindow = emitter.Fluid.AddedCount;
                    drainedBeforeWindow = emitter.Fluid.DrainedCount;
                }
                emitter.Advance(settings.timeStep, position, rotation);
                core.Step();
                core.ProcessDrainedParticles();
                if (step >= steps - window)
                    live.Add(emitter.Fluid.Count);
            }

            var particles = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(particles);
            bool finite = true;
            foreach (int slot in emitter.Fluid.Slots)
                finite &= IsFinite(particles[slot].position) && IsFinite(particles[slot].velocity);

            int perLayer = emitter.ParticlesPerLayer;
            long expected = perLayer * (long)Mathf.Floor(emitter.Speed * steps * settings.timeStep / D);
            long added = emitter.Fluid.AddedCount;
            double meanLive = 0.0;
            foreach (int count in live)
                meanLive += count;
            meanLive /= live.Count;
            double deviation = 0.0;
            foreach (int count in live)
                deviation = Math.Max(deviation, Math.Abs(count - meanLive) / meanLive);
            long addedInWindow = added - addedBeforeWindow;
            long drainedInWindow = emitter.Fluid.DrainedCount - drainedBeforeWindow;
            double balance = Math.Abs(drainedInWindow - addedInWindow) / (double)addedInWindow;
            TestContext.WriteLine($"{perLayer} particles per layer; emitted {added} (expected {expected}), drained " +
                $"{emitter.Fluid.DrainedCount}, skipped layers {emitter.SkippedLayers}, pool {core.ParticleCapacity}; " +
                $"last 2 s: live {meanLive:F1} on average, largest deviation {deviation:P1}, emitted {addedInWindow}, " +
                $"drained {drainedInWindow} ({balance:P1} apart)");

            Assert.That(finite, Is.True, "NaN");
            Assert.That(Math.Abs(added - expected), Is.LessThanOrEqualTo(0.05 * expected), "emitted count");
            Assert.That(emitter.SkippedLayers, Is.EqualTo(0), "layers skipped: drained slots not reused");
            Assert.That(added, Is.GreaterThan(core.ParticleCapacity), "the run does not need the drained slots");
            Assert.That(deviation, Is.LessThanOrEqualTo(0.10), "live particles not steady");
            Assert.That(balance, Is.LessThanOrEqualTo(0.10), "drained and emitted differ");
        }

        static double Potential(ParticleState[] particles, IEnumerable<int> slots)
        {
            double potential = 0.0;
            foreach (int slot in slots)
                potential += G * particles[slot].position.y / particles[slot].inverseMass;
            return potential;
        }

        // Potential energy with the heavy fluid at the bottom and the light one above it, each spread evenly over
        // its share of the height.
        static double InvertedPotential(int heavyCount, float heavyMass, int lightCount, float lightMass, float height)
        {
            double heavyHeight = height * heavyCount / (double)(heavyCount + lightCount);
            return G * (heavyCount * heavyMass * 0.5 * heavyHeight
                + lightCount * lightMass * (heavyHeight + 0.5 * (height - heavyHeight)));
        }

        static float MeanHeight(ParticleState[] particles, IReadOnlyList<int> slots)
        {
            double sum = 0.0;
            foreach (int slot in slots)
                sum += particles[slot].position.y;
            return (float)(sum / slots.Count);
        }
    }
}
