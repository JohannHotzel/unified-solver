using System;
using System.Collections.Generic;
using System.Linq;
using NUnit.Framework;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Phase 5 building blocks: voxelization, shape matching of free rigid bodies, distance field contacts, the stack
    /// of Flex Fig. 10, soft and plastic bodies. Bounds are derived in the comments before the first run.
    /// </summary>
    public class BodyTests
    {
        const float G = 9.81f;
        const float R = 0.025f;
        const float Spacing = 2f * R;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        static SolverSettings Settings(int substeps, bool gravity, int maxParticles = 4096) => new()
        {
            timeStep = 1f / 60f,
            substeps = substeps,
            iterations = 1,
            maxParticles = maxParticles,
            particleRadius = R,
            gravity = gravity ? new Vector3(0f, -G, 0f) : Vector3.zero,
            groundPlane = gravity,
            damping = 0f,
        };

        // A 4x4x4 box: centres at ±r and ±3r on every axis. The outer 56 particles lie r inside the surface, the
        // inner 8 lie 3r inside and tie on all three axes, so their gradient is the diagonal. A box one particle
        // thick has no inside direction on its mid plane: the 4 particles off the edges get a zero gradient.
        [Test]
        public void BoxShape_HasWholeParticlesAndExactDistances()
        {
            BodyShape cube = BodyShape.Box(Vector3.one * 0.2f, R);
            Assert.That(cube.Count, Is.EqualTo(64));
            Assert.That(cube.ParticleBounds.size.x, Is.EqualTo(0.2f).Within(1e-6f));
            int inner = 0;
            for (int i = 0; i < cube.Count; i++)
            {
                Vector3 p = cube.Positions[i];
                Vector4 sdf = cube.Sdf[i];
                var gradient = (Vector3)sdf;
                bool isInner = Mathf.Max(Mathf.Abs(p.x), Mathf.Max(Mathf.Abs(p.y), Mathf.Abs(p.z))) < 2f * R;
                Assert.That(sdf.w, Is.EqualTo(isInner ? -3f * R : -R).Within(1e-6f), $"distance of particle {i}");
                Assert.That(gradient.magnitude, Is.EqualTo(1f).Within(1e-5f), $"gradient of particle {i}");
                Assert.That(Vector3.Dot(gradient, p), Is.GreaterThan(0f), "gradients point out of the box");
                if (isInner)
                {
                    inner++;
                    Assert.That(Mathf.Abs(gradient.x), Is.EqualTo(1f / Mathf.Sqrt(3f)).Within(1e-5f));
                }
            }
            Assert.That(inner, Is.EqualTo(8));

            BodyShape plate = BodyShape.Box(new Vector3(0.2f, 0.05f, 0.2f), R);
            Assert.That(plate.Count, Is.EqualTo(16));
            int zero = 0;
            foreach (Vector4 sdf in plate.Sdf)
            {
                Assert.That(sdf.w, Is.EqualTo(-R).Within(1e-6f));
                Assert.That(sdf.y, Is.EqualTo(0f), "no direction across the mid plane");
                if (((Vector3)sdf).sqrMagnitude == 0f)
                    zero++;
            }
            Assert.That(zero, Is.EqualTo(4));
        }

        // Torus volume 2π² R a² = 4.80e-3 m³, 38.4 lattice cells of (2r)³. A lattice this coarse against a tube of
        // 1.8 cells diameter gains or loses whole rows of points, so the count is bounded by ±25 %. The lattice is
        // centred on the symmetric bounds, so the points are symmetric and their centroid is the origin; none may
        // fall into the hole or outside the tube.
        [Test]
        public void TorusShape_IsARingOfAboutItsVolume()
        {
            const float major = 0.12f, minor = 0.045f;
            BodyShape ring = BodyShape.Torus(major, minor, R);
            float cells = 2f * Mathf.PI * Mathf.PI * major * minor * minor / ring.CellVolume;
            Assert.That(ring.Count, Is.InRange(0.75f * cells, 1.25f * cells));

            Vector3 centroid = Vector3.zero;
            for (int i = 0; i < ring.Count; i++)
            {
                Vector3 p = ring.Positions[i];
                centroid += p;
                float tube = new Vector2(new Vector2(p.x, p.z).magnitude - major, p.y).magnitude;
                Assert.That(tube, Is.LessThan(minor), "inside the tube");
                float length = ((Vector3)ring.Sdf[i]).magnitude;
                Assert.That(length < 1e-6f || Mathf.Abs(length - 1f) < 1e-5f, Is.True, "unit or zero gradient");
                Assert.That(ring.Sdf[i].w, Is.EqualTo(tube - minor).Within(1e-5f));
            }
            Assert.That((centroid / ring.Count).magnitude, Is.LessThan(1e-4f));
        }

        // A sphere of radius 0.2 as an icosphere (level 4, at most 0.11 mm inside the sphere) baked at 64 cells
        // (6.25 mm). Trilinear interpolation of |p| - 0.2 errs by about h² / (8 |p|) = 0.05 mm at |p| = 0.1, so the
        // field must match the analytic distance within 1 mm away from the centre kink (|p| >= 0.05) and inside the
        // grid (|p| <= 0.22; the grid ends 4 cells beyond the mesh, at 0.225, and is only an upper bound beyond). Voxelizing
        // the baked field and the analytic function on the same lattice may then only disagree for points within
        // 1 mm of the surface: at most 2 % of the points (+2). Gradients must agree with p / |p| to 0.99 away from
        // the centre, where the field is smooth.
        [Test]
        public void SdfShape_MatchesTheAnalyticSphere()
        {
            const float radius = 0.2f;
            Mesh mesh = ClothMeshes.Icosphere(radius, 4);
            SolverSdf sdf = SdfBaker.Bake(mesh, 64, 4);
            try
            {
                for (int i = 0; i < 200; i++)
                {
                    float t = i / 199f;
                    var p = new Vector3(Mathf.Sin(7f * t), Mathf.Cos(11f * t), Mathf.Sin(5f * t + 1f)).normalized *
                        Mathf.Lerp(0.05f, 0.22f, t);
                    Assert.That(sdf.Sample(p), Is.EqualTo(p.magnitude - radius).Within(1e-3f), $"sample at {p}");
                }

                var bounds = new Bounds();
                bounds.SetMinMax(sdf.BoundsMin, sdf.BoundsMax);
                BodyShape baked = BodyShape.FromSdf(sdf, R);
                BodyShape analytic = BodyShape.FromSignedDistance(p => p.magnitude - radius, bounds, R);
                Assert.That(Mathf.Abs(baked.Count - analytic.Count), Is.LessThanOrEqualTo(0.02f * analytic.Count + 2f));
                for (int i = 0; i < baked.Count; i++)
                {
                    Vector3 p = baked.Positions[i];
                    if (p.magnitude > Spacing)
                    {
                        Assert.That(Vector3.Dot((Vector3)baked.Sdf[i], p.normalized), Is.GreaterThan(0.99f),
                            $"gradient at {p}");
                    }
                }
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(mesh);
                UnityEngine.Object.DestroyImmediate(sdf);
            }
        }

        // A free body without gravity, moving at 0.5 m/s and spinning at 3 rad/s about a principal axis.
        //  - Shape matching moves particles by goals that sum to zero momentum: linear momentum within 1e-3 and the
        //    centre of mass on its straight line within 1 mm after 2 s.
        //  - Every particle sits on its goal at the end of a substep: deviation from the body transform below 1e-4 m.
        //  - Spin: projecting a linearly predicted rotation onto the rigid shape shortens each substep's rotation,
        //    a_(k+1) = atan(sin a_k / (2 - cos a_k)) ~ a_k (1 - a_k²), starting from a_1 = atan(omega h). The rest
        //    is the solver: the measured spin must be within 0.5 % of that recursion (0.9817 of the initial spin
        //    after 2 s). Long thin bodies are the hard case for the rotation extraction.
        [TestCase("box 2:1:1 about its long axis")]
        [TestCase("box 2:1:1 about a short axis")]
        [TestCase("rod 8:1:1 about its long axis")]
        [TestCase("torus about a diameter")]
        [TestCase("torus about its axis")]
        public void FreeBody_ConservesMomentumAndSpin(string label)
        {
            (BodyShape shape, Vector3 axis) = label switch
            {
                "box 2:1:1 about its long axis" => (BodyShape.Box(new Vector3(0.4f, 0.2f, 0.2f), R), Vector3.right),
                "box 2:1:1 about a short axis" => (BodyShape.Box(new Vector3(0.4f, 0.2f, 0.2f), R), Vector3.up),
                "rod 8:1:1 about its long axis" => (BodyShape.Box(new Vector3(0.8f, 0.1f, 0.1f), R), Vector3.right),
                "torus about a diameter" => (BodyShape.Torus(0.12f, 0.045f, R), Vector3.right),
                _ => (BodyShape.Torus(0.12f, 0.045f, R), Vector3.up),
            };
            const float spin = 3f;
            const int steps = 120;
            var velocity = new Vector3(0.5f, 0.2f, 0f);
            SolverSettings settings = Settings(16, gravity: false);
            using var core = new SolverCore(settings);
            using var body = new BodyInstance(core, shape, Vector3.zero, Quaternion.identity, BodySettings.Default,
                velocity, axis * spin);
            Vector3 c0 = Vector3.zero;
            foreach (Vector3 p in shape.Positions)
                c0 += p;
            c0 /= shape.Count;

            for (int i = 0; i < steps; i++)
                core.Step();
            Quaternion before = body.ReadState().rotation;
            core.Step();
            BodyState state = body.ReadState();
            (state.rotation * Quaternion.Inverse(before)).ToAngleAxis(out float degrees, out Vector3 measuredAxis);
            float measuredSpin = degrees * Mathf.Deg2Rad / settings.timeStep;

            double h = settings.SubstepDeltaTime;
            double increment = Math.Atan(spin * h), lastStep = 0.0;
            int substeps = (steps + 1) * settings.substeps;
            for (int k = 1; k <= substeps; k++)
            {
                if (k > substeps - settings.substeps)
                    lastStep += increment;
                increment = Math.Atan(Math.Sin(increment) / (2.0 - Math.Cos(increment)));
            }
            double expectedSpin = lastStep / settings.timeStep;

            var particles = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(particles);
            Vector3 momentum = Vector3.zero;
            float deviation = 0f;
            for (int i = 0; i < shape.Count; i++)
            {
                ParticleState s = particles[body.Slots[i]];
                momentum += s.velocity / s.inverseMass;
                deviation = Mathf.Max(deviation,
                    Vector3.Distance(s.position, state.restToSolver.MultiplyPoint3x4(shape.Positions[i])));
            }
            Vector3 expectedMomentum = body.Mass * velocity;
            float time = (steps + 1) * settings.timeStep;
            TestContext.WriteLine($"{label}: spin ratio {measuredSpin / spin:F5} (expected {expectedSpin / spin:F5}), " +
                $"momentum error {(momentum - expectedMomentum).magnitude / expectedMomentum.magnitude:E2}, " +
                $"centre error {(state.centerOfMass - (c0 + velocity * time)).magnitude:E2} m, rigid deviation {deviation:E2} m");

            Assert.That(Vector3.Dot(measuredAxis, axis), Is.GreaterThan(0.999f), "spin axis");
            Assert.That(measuredSpin / expectedSpin, Is.EqualTo(1.0).Within(0.005), "spin");
            Assert.That((momentum - expectedMomentum).magnitude / expectedMomentum.magnitude, Is.LessThan(1e-3f));
            Assert.That((state.centerOfMass - (c0 + velocity * time)).magnitude, Is.LessThan(1e-3f), "centre of mass");
            Assert.That(deviation, Is.LessThan(1e-4f), "rigid");
        }

        // Flex Fig. 6 and §5.1: two cubes (4x4x4) overlap by 62.5 % along x, with their lattices interleaved (offset
        // half a spacing on y and z), so every particle of one sits in a cell of the other. Plain sphere contacts push
        // in all directions and lock such bodies (Fig. 6); with the distance field each pair is pushed along the
        // gradient of the particle nearer to its surface (Eq. 17) and the bodies come apart. Without gravity, 2 s:
        //  - distance field: separated, no pair of particles of different bodies closer than 2r - 1 mm,
        //  - plain spheres: still locked, some pair closer than 2r - 2 mm,
        //  - total momentum stays zero (below 1e-3 of the mass times 1 m/s),
        //  - no explosion: every pair separates at the depenetration speed (1 m/s) along its normal, and the normals
        //    of a box's distance field lie at most 54.7° (cube diagonal) off the axis the bodies leave along, so
        //    the relative speed stays below sqrt(3) m/s.
        // Redesigned after the first run (see ROADMAP, Phase 5): the first version demanded separation along x
        // (lateral offset changed by less than 2 cm), turns below 5° and a relative speed of at most 1.1 m/s, on the
        // misreading that Eq. 17 finds the least penetration of the bodies. It picks the gradient per pair: the
        // interior particles of a 4x4x4 cube lie on the medial axis and its edges and corners on ties, all with
        // diagonal gradients, and pairs at the nearly coincident y and z faces push sideways. The first run measured
        // a lateral drift of 0.98 m, turns of 50° and 93°, and 1.25 m/s; 8x8x8 cubes turn like gears and leave
        // along -x. Flex claims only that the bodies separate instead of locking (Fig. 6 and 7: "particles on the
        // medial axis are assigned a gradient direction arbitrarily"), which is what this test now checks.
        [TestCase(true)]
        [TestCase(false)]
        public void InterpenetratingBodies_SeparateOnlyWithDistanceFields(bool distanceField)
        {
            SolverSettings settings = Settings(16, gravity: false);
            settings.maxDepenetrationSpeed = 1f;
            BodyShape cube = BodyShape.Box(Vector3.one * 0.2f, R);
            var offset = new Vector3(1.5f * Spacing, 0.5f * Spacing, 0.5f * Spacing);

            using var core = new SolverCore(settings);
            int[] a = AddCube(core, cube, Vector3.zero, distanceField);
            int[] b = AddCube(core, cube, offset, distanceField);
            for (int i = 0; i < 120; i++)
                core.Step();

            var particles = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(particles);
            float closest = float.MaxValue, mass = 0f;
            Vector3 momentum = Vector3.zero, va = Vector3.zero, vb = Vector3.zero;
            foreach (int i in a)
            {
                foreach (int j in b)
                    closest = Mathf.Min(closest, Vector3.Distance(particles[i].position, particles[j].position));
                va += particles[i].velocity / a.Length;
            }
            foreach (int j in b)
                vb += particles[j].velocity / b.Length;
            foreach (int i in a.Concat(b))
            {
                momentum += particles[i].velocity / particles[i].inverseMass;
                mass += 1f / particles[i].inverseMass;
            }
            TestContext.WriteLine($"distance field {distanceField}: closest {closest:F5} m, relative speed " +
                $"{(vb - va).magnitude:F3} m/s, momentum {momentum.magnitude / mass:E2} m/s");

            if (distanceField)
                Assert.That(closest, Is.GreaterThanOrEqualTo(2f * R - 1e-3f), "separated");
            else
                Assert.That(closest, Is.LessThan(2f * R - 2e-3f), "locked");
            Assert.That(momentum.magnitude, Is.LessThan(1e-3f * mass), "momentum");
            Assert.That((vb - va).magnitude, Is.LessThanOrEqualTo(Mathf.Sqrt(3f)), "depenetration speed");
        }

        static int[] AddCube(SolverCore core, BodyShape cube, Vector3 position, bool distanceField)
        {
            var slots = new int[cube.Count];
            Assert.That(core.TryAllocateParticles(slots), Is.True);
            int phase = ParticlePhase.Make(core.AllocateGroup());
            float mass = 1000f * cube.CellVolume;
            var states = new ParticleState[cube.Count];
            var masses = new float[cube.Count];
            for (int i = 0; i < cube.Count; i++)
            {
                states[i] = new ParticleState(position + cube.Positions[i], 1f / mass, phase);
                masses[i] = mass;
            }
            core.WriteParticles(slots, states);
            core.AddShapeMatching(slots, cube.Positions, masses,
                distanceField ? cube.Sdf : ReadOnlySpan<Vector4>.Empty, ShapeMatchingProperties.Rigid, position,
                Quaternion.identity);
            return slots;
        }

        // Flex Fig. 10: ten 0.2 m boxes (4x4x4) stacked 2 m high with 1 mm gaps, 16 substeps. Jacobi contacts
        // pass support up one contact per substep, so without mass scaling the stack sags and oscillates; with
        // k = 5 / m (Flex Eq. 21) it must settle. Bounds for the scaled stack, at 2 s and again at 4 s:
        //  - every particle slower than 0.01 m/s,
        //  - compression of the stack (ideal top centre 1.9 m minus the measured one) below 20 mm, 1 % of its height,
        //  - every box tilted by less than 1° and drifted sideways by less than 5 mm.
        // The scaled stack must not be compressed more than the unscaled one (+1 mm); the unscaled one is reported.
        // The second case is the same at the time step of the sample scenes, with the same bounds.
        [TestCase(1f / 60f, 16)]
        [TestCase(0.02f, 20)]
        public void Stack_ComesToRest(float timeStep, int substeps)
        {
            StackResult unscaled = RunStack(0f, timeStep, substeps);
            StackResult scaled = RunStack(5f, timeStep, substeps);
            TestContext.WriteLine($"k = 0: {unscaled}");
            TestContext.WriteLine($"k = 5: {scaled}");

            foreach (StackSample sample in new[] { scaled.at2, scaled.at4 })
            {
                Assert.That(sample.maxSpeed, Is.LessThan(0.01f), $"at rest at {sample.time} s");
                Assert.That(sample.compression, Is.LessThan(0.02f), $"compression at {sample.time} s");
                Assert.That(sample.maxTilt, Is.LessThan(1f), $"tilt at {sample.time} s");
                Assert.That(sample.maxDrift, Is.LessThan(0.005f), $"drift at {sample.time} s");
                Assert.That(sample.finite, Is.True);
            }
            Assert.That(scaled.at4.compression, Is.LessThanOrEqualTo(unscaled.at4.compression + 1e-3f));
        }

        struct StackSample
        {
            public float time, maxSpeed, compression, maxTilt, maxDrift;
            public bool finite;

            public override string ToString() =>
                $"t {time} s: max speed {maxSpeed:F4} m/s, compression {compression * 1000f:F2} mm, " +
                $"tilt {maxTilt:F3}°, drift {maxDrift * 1000f:F2} mm";
        }

        struct StackResult
        {
            public StackSample at2, at4;

            public override string ToString() => $"{at2} | {at4}";
        }

        static StackResult RunStack(float stackMassScale, float timeStep, int substeps)
        {
            const int boxes = 10;
            const float size = 0.2f, gap = 1e-3f;
            SolverSettings settings = Settings(substeps, gravity: true);
            settings.timeStep = timeStep;
            settings.stackMassScale = stackMassScale;
            BodyShape box = BodyShape.Box(Vector3.one * size, R);

            using var core = new SolverCore(settings);
            var bodies = new List<BodyInstance>();
            var starts = new Vector3[boxes];
            try
            {
                for (int i = 0; i < boxes; i++)
                {
                    starts[i] = new Vector3(0f, 0.5f * size + i * (size + gap), 0f);
                    bodies.Add(new BodyInstance(core, box, starts[i], Quaternion.identity, BodySettings.Default));
                }

                var result = new StackResult();
                int steps = Mathf.RoundToInt(4f / timeStep);
                for (int step = 1; step <= steps; step++)
                {
                    core.Step();
                    if (step == steps / 2)
                        result.at2 = MeasureStack(core, bodies, starts, size, 2f);
                    else if (step == steps)
                        result.at4 = MeasureStack(core, bodies, starts, size, 4f);
                }
                return result;
            }
            finally
            {
                foreach (BodyInstance body in bodies)
                    body.Dispose();
            }
        }

        static StackSample MeasureStack(SolverCore core, List<BodyInstance> bodies, Vector3[] starts, float size,
            float time)
        {
            var particles = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(particles);
            var sample = new StackSample { time = time, finite = true };
            for (int i = 0; i < bodies.Count; i++)
            {
                foreach (int slot in bodies[i].Slots)
                {
                    sample.maxSpeed = Mathf.Max(sample.maxSpeed, particles[slot].velocity.magnitude);
                    sample.finite &= float.IsFinite(particles[slot].position.x + particles[slot].position.y +
                        particles[slot].position.z);
                }
                BodyState state = bodies[i].ReadState();
                sample.maxTilt = Mathf.Max(sample.maxTilt, Quaternion.Angle(Quaternion.identity, state.rotation));
                Vector3 c = state.centerOfMass;
                sample.maxDrift = Mathf.Max(sample.maxDrift, new Vector2(c.x - starts[i].x, c.z - starts[i].z).magnitude);
                if (i == bodies.Count - 1)
                    sample.compression = 0.5f * size + (bodies.Count - 1) * size - c.y;
            }
            return sample;
        }

        // A soft cube of 4 layers with compliance alpha per unit mass resting on the ground. Every particle is held
        // by a spring of stiffness m / alpha towards its place in the best-fitting rigid pose. The upper layers hang
        // gα below their places, and since the places keep the centre of mass, the bottom layer lies (L - 1) gα
        // above its own: the distance from the bottom to the top layer shrinks by L g alpha = 19.6 mm for
        // alpha = 5e-4 s². XPBD with one iteration per substep reaches this static balance exactly, so the measured
        // squash (mean over the last 0.5 s of 4 s, viscous damping 5 / s to settle) must lie in [0.98, 1.03] of it
        // for 8, 16 and 32 substeps, and the three may differ by at most 3 %.
        [Test]
        public void SoftBody_SquashesByTheAnalyticAmount()
        {
            const float alpha = 5e-4f;
            const int layers = 4;
            float expected = layers * G * alpha;
            var squashes = new List<float>();
            foreach (int substeps in new[] { 8, 16, 32 })
            {
                SolverSettings settings = Settings(substeps, gravity: true);
                settings.damping = 5f;
                using var core = new SolverCore(settings);
                BodyShape cube = BodyShape.Box(Vector3.one * (layers * Spacing), R);
                var material = new BodySettings
                {
                    density = 1000f,
                    shapeMatching = new ShapeMatchingProperties { compliance = alpha },
                };
                using var body = new BodyInstance(core, cube, new Vector3(0f, 0.1f + 1e-3f, 0f), Quaternion.identity,
                    material);
                float sum = 0f;
                int samples = 0;
                for (int step = 1; step <= 240; step++)
                {
                    core.Step();
                    if (step > 210)
                    {
                        sum += LayerGap(core, body, cube);
                        samples++;
                    }
                }
                float squash = (layers - 1) * Spacing - sum / samples;
                squashes.Add(squash);
                TestContext.WriteLine($"{substeps} substeps: squash {squash * 1000f:F3} mm, ratio {squash / expected:F4}");
                Assert.That(squash / expected, Is.InRange(0.98f, 1.03f), $"{substeps} substeps");
            }
            float min = Mathf.Min(squashes[0], Mathf.Min(squashes[1], squashes[2]));
            float max = Mathf.Max(squashes[0], Mathf.Max(squashes[1], squashes[2]));
            Assert.That(max / min, Is.LessThanOrEqualTo(1.03f), "substep independence");
        }

        // The same cube loaded by gravity for 2 s, then unloaded (gravity off) for 2 s with damping 5 / s.
        //  - Elastic: it springs back to its rest height (bottom-to-top layer distance 3 spacings) within 1 mm.
        //  - Plastic (yield 0.02, creep 10 / s, max 0.3): the load strains it by about 13 % > yield, so it flows
        //    until the permanent deformation reaches its maximum; after unloading it keeps more than half of the
        //    height it lost under load.
        //  - Plastic flow keeps the volume: the determinant of the rest-to-solver map within ±3 % of 1 after
        //    unloading, when the elastic part has relaxed.
        [TestCase(false)]
        [TestCase(true)]
        public void PlasticBody_KeepsItsDeformation(bool plastic)
        {
            const int layers = 4;
            SolverSettings settings = Settings(16, gravity: true);
            settings.damping = 5f;
            using var core = new SolverCore(settings);
            BodyShape cube = BodyShape.Box(Vector3.one * (layers * Spacing), R);
            var properties = new ShapeMatchingProperties { compliance = 5e-4f };
            if (plastic)
            {
                properties.plasticYield = 0.02f;
                properties.plasticCreep = 10f;
                properties.plasticMax = 0.3f;
            }
            using var body = new BodyInstance(core, cube, new Vector3(0f, 0.1f + 1e-3f, 0f), Quaternion.identity,
                new BodySettings { density = 1000f, shapeMatching = properties });

            for (int step = 0; step < 120; step++)
                core.Step();
            float loaded = LayerGap(core, body, cube);
            settings.gravity = Vector3.zero;
            for (int step = 0; step < 120; step++)
                core.Step();
            float unloaded = LayerGap(core, body, cube);
            float rest = (layers - 1) * Spacing;
            float volume = body.ReadState().restToSolver.determinant;
            TestContext.WriteLine($"plastic {plastic}: loaded gap {loaded * 1000f:F2} mm, unloaded {unloaded * 1000f:F2} mm " +
                $"(rest {rest * 1000f:F2} mm), volume ratio {volume:F4}");

            if (plastic)
            {
                Assert.That(rest - unloaded, Is.GreaterThan(0.5f * (rest - loaded)), "keeps its deformation");
                Assert.That(volume, Is.EqualTo(1f).Within(0.03f), "volume");
            }
            else
            {
                Assert.That(unloaded, Is.EqualTo(rest).Within(1e-3f), "springs back");
            }
        }

        // Mean height of the top layer minus mean height of the bottom layer of a box body (layers by rest y).
        static float LayerGap(SolverCore core, BodyInstance body, BodyShape shape)
        {
            float bottom = float.MaxValue, top = float.MinValue;
            foreach (Vector3 p in shape.Positions)
            {
                bottom = Mathf.Min(bottom, p.y);
                top = Mathf.Max(top, p.y);
            }
            var particles = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(particles);
            float topSum = 0f, bottomSum = 0f;
            int topCount = 0, bottomCount = 0;
            for (int i = 0; i < shape.Count; i++)
            {
                float y = particles[body.Slots[i]].position.y;
                if (Mathf.Abs(shape.Positions[i].y - top) < 1e-4f)
                {
                    topSum += y;
                    topCount++;
                }
                else if (Mathf.Abs(shape.Positions[i].y - bottom) < 1e-4f)
                {
                    bottomSum += y;
                    bottomCount++;
                }
            }
            return topSum / topCount - bottomSum / bottomCount;
        }
    }
}
