using NUnit.Framework;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Kinematic collision shapes: projection out of every shape type, the SDF bake, and friction against a moving
    /// shape. Bounds are derived in the comments before the first run.
    /// </summary>
    public class ColliderTests
    {
        const float G = 9.81f;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        // Particles scattered in and around a shape at a random pose. One substep with an unlimited depenetration
        // speed must push every overlapping particle to the surface plus r. The shapes are convex and evaluated
        // exactly, so the only error is float rounding: bound 1e-4 m. Particles that started clear of the shape
        // must not move at all (no gravity, no velocity, no particle contacts within one group).
        [TestCase(ColliderShapeType.Sphere)]
        [TestCase(ColliderShapeType.Capsule)]
        [TestCase(ColliderShapeType.Box)]
        [TestCase(ColliderShapeType.Plane)]
        public void OverlappingParticles_ArePushedToTheSurface(ColliderShapeType type)
        {
            var settings = SolverTestUtility.Settings(substeps: 1);
            settings.maxParticles = 512;
            settings.maxDepenetrationSpeed = SolverSettings.MaxDepenetrationSpeedLimit;
            using var core = new SolverCore(settings);
            float r = settings.particleRadius;

            Quaternion rotation = Quaternion.Euler(30f, 50f, -20f);
            var position = new Vector3(0.3f, 1.2f, -0.4f);
            SolverColliderShape shape = type switch
            {
                ColliderShapeType.Sphere => SolverColliderShape.Sphere(1, position, 0.6f),
                ColliderShapeType.Capsule => SolverColliderShape.Capsule(1, position, rotation, 0.3f, 0.5f),
                ColliderShapeType.Box => SolverColliderShape.Box(1, position, rotation, new Vector3(0.6f, 0.3f, 0.45f)),
                _ => SolverColliderShape.Plane(1, position, rotation),
            };
            shape.rotation = type == ColliderShapeType.Sphere ? rotation : shape.rotation;
            core.SetColliders(new[] { shape });

            const int count = 400;
            int[] slots = SolverTestUtility.Allocate(core, count);
            var random = new System.Random(5);
            // Rejection sampling: the first half overlaps the shape, the second half is clear of it.
            var states = new ParticleState[count];
            for (int i = 0; i < count;)
            {
                Vector3 p = position + new Vector3(Range(random, 1.2f), Range(random, 1.2f), Range(random, 1.2f));
                if (AnalyticDistance(shape, p) < r == i < count / 2)
                    states[i++] = new ParticleState(p, 1f);
            }
            core.WriteParticles(slots, states);

            core.Step();

            var all = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(all);
            for (int i = 0; i < count; i++)
            {
                float after = AnalyticDistance(shape, all[slots[i]].position);
                Assert.That(after, Is.GreaterThanOrEqualTo(r - 1e-4f), $"particle {i} still overlaps");
                if (i >= count / 2)
                    Assert.That(all[slots[i]].position, Is.EqualTo(states[i].position), $"particle {i} moved");
            }
        }

        // The bake computes exact distances to the triangles at the grid samples, so on the unit cube mesh it must
        // match the analytic box distance up to float rounding (bound 1e-4 m), including the sign.
        [Test]
        public void BakedCube_MatchesTheAnalyticBoxDistance()
        {
            Mesh cube = Resources.GetBuiltinResource<Mesh>("Cube.fbx");
            SolverSdf sdf = SdfBaker.Bake(cube, cellsAlongLongestAxis: 16, paddingCells: 4);
            try
            {
                Vector3Int n = sdf.Resolution;
                Assert.That(n, Is.EqualTo(new Vector3Int(25, 25, 25)));
                float maxError = 0f;
                for (int z = 0; z < n.z; z++)
                for (int y = 0; y < n.y; y++)
                for (int x = 0; x < n.x; x++)
                {
                    float expected = BoxDistance(sdf.SamplePosition(x, y, z), 0.5f * Vector3.one);
                    maxError = Mathf.Max(maxError, Mathf.Abs(sdf[x, y, z] - expected));
                }
                TestContext.WriteLine($"max error {maxError:E2}");
                Assert.That(maxError, Is.LessThan(1e-4f));
            }
            finally
            {
                Object.DestroyImmediate(sdf);
            }
        }

        // The baked cube used as a collider, scaled by 2 and rotated. Particles overlap the surface by up to one cell,
        // as a particle that moves less than a cell per substep would (deep overlap on the medial axis cannot be
        // resolved by one step along a gradient and does not occur in practice). Trilinear interpolation reproduces
        // a linear distance exactly, and more than two cells from an edge every sample the stencil touches lies in
        // the face's linear region, so those particles end at r within float rounding (bound 1e-3 m). Near edges and
        // corners the distance is not linear within a cell; there the bound is half a cell.
        [Test]
        public void SdfCollider_PushesParticlesOutOfTheBakedCube()
        {
            Mesh cube = Resources.GetBuiltinResource<Mesh>("Cube.fbx");
            SolverSdf sdf = SdfBaker.Bake(cube, cellsAlongLongestAxis: 32, paddingCells: 4);
            try
            {
                var settings = SolverTestUtility.Settings(substeps: 1);
                settings.maxParticles = 512;
                settings.maxDepenetrationSpeed = SolverSettings.MaxDepenetrationSpeedLimit;
                using var core = new SolverCore(settings);
                float r = settings.particleRadius;
                const float scale = 2f;
                float cell = sdf.CellSize * scale;
                var position = new Vector3(0.2f, 1f, 0.1f);
                Quaternion rotation = Quaternion.Euler(10f, 35f, 5f);
                core.SetColliders(new[] { SolverColliderShape.FromSdf(1, sdf, position, rotation, scale) });
                var box = SolverColliderShape.Box(2, position, rotation, 0.5f * scale * Vector3.one);

                const int count = 400;
                int[] slots = SolverTestUtility.Allocate(core, count);
                var random = new System.Random(9);
                var states = new ParticleState[count];
                for (int i = 0; i < count;)
                {
                    Vector3 p = position + rotation * new Vector3(Range(random, 1.15f), Range(random, 1.15f),
                        Range(random, 1.15f));
                    float distance = AnalyticDistance(box, p);
                    if (distance >= r - cell && distance < r)
                        states[i++] = new ParticleState(p, 1f);
                }
                core.WriteParticles(slots, states);

                core.Step();

                var all = new ParticleState[core.ParticleCapacity];
                core.ReadParticles(all);
                float worstFace = float.MaxValue;
                float worstEdge = float.MaxValue;
                for (int i = 0; i < count; i++)
                {
                    Vector3 p = all[slots[i]].position;
                    float distance = AnalyticDistance(box, p);
                    Vector3 local = Quaternion.Inverse(rotation) * (p - position);
                    if (DistanceToEdges(local, 0.5f * scale) > 2f * cell)
                        worstFace = Mathf.Min(worstFace, distance);
                    else
                        worstEdge = Mathf.Min(worstEdge, distance);
                }
                TestContext.WriteLine($"closest to the surface: faces {worstFace:F5} m, edges {worstEdge:F5} m, r {r}");
                Assert.That(worstFace, Is.GreaterThanOrEqualTo(r - 1e-3f));
                Assert.That(worstEdge, Is.GreaterThanOrEqualTo(r - 0.5f * cell));
            }
            finally
            {
                Object.DestroyImmediate(sdf);
            }
        }

        // A particle rests on a large box that starts to move sideways at v = 1 m/s. Like the slide on the ground,
        // kinetic friction accelerates it at mu_k g until it moves with the box: after v / (mu_k g) = 0.25 s, having
        // slipped v^2 / (2 mu_k g) = 0.127 m against the box. Bound: 2 % on the slip, 1 % on the final speed.
        // Without friction the particle stays where it is (bound 1e-4 m).
        [TestCase(true)]
        [TestCase(false)]
        public void MovingBox_DragsARestingParticleByFriction(bool friction)
        {
            var settings = SolverTestUtility.Settings(substeps: 8);
            settings.gravity = new Vector3(0f, -G, 0f);
            using var core = new SolverCore(settings);
            float r = settings.particleRadius;
            int[] slots = SolverTestUtility.Allocate(core, 1);
            core.WriteParticles(slots, new[] { new ParticleState(new Vector3(0f, r, 0f), 1f) });

            const float v = 1f;
            const int steps = 60;
            Vector3 boxCenter = new(0f, -0.5f, 0f);
            for (int i = 0; i < steps; i++)
            {
                SolverColliderShape box = SolverColliderShape.Box(7,
                    boxCenter + new Vector3(v * settings.timeStep * i, 0f, 0f), Quaternion.identity,
                    new Vector3(5f, 0.5f, 5f));
                box.staticFriction = friction ? 0.5f : 0f;
                box.dynamicFriction = friction ? 0.4f : 0f;
                core.SetColliders(new[] { box });
                core.Step();
            }

            ParticleState p = core.ReadParticle(slots[0]);
            float boxTravel = v * settings.timeStep * (steps - 1);
            Assert.That(p.position.y, Is.EqualTo(r).Within(1e-4f));
            if (friction)
            {
                float expectedSlip = v * v / (2f * 0.4f * G);
                float slip = boxTravel - p.position.x;
                TestContext.WriteLine($"slip {slip:F4} m, expected {expectedSlip:F4} m; speed {p.velocity.x:F4} m/s");
                Assert.That(slip, Is.EqualTo(expectedSlip).Within(0.02f * expectedSlip));
                Assert.That(p.velocity.x, Is.EqualTo(v).Within(0.01f * v));
            }
            else
            {
                Assert.That(p.position.x, Is.EqualTo(0f).Within(1e-4f));
            }
        }

        [Test]
        public void InvalidShapes_AreRejected()
        {
            using var core = new SolverCore(SolverTestUtility.Settings());
            Assert.Throws<System.ArgumentException>(() => core.SetColliders(new[]
                { SolverColliderShape.Sphere(1, Vector3.zero, 0f) }));
            Assert.Throws<System.ArgumentException>(() => core.SetColliders(new[]
                { SolverColliderShape.Sphere(1, Vector3.zero, 1f), SolverColliderShape.Sphere(1, Vector3.one, 1f) }));
            Assert.Throws<System.ArgumentException>(() => core.SetColliders(new[]
                { SolverColliderShape.FromSdf(1, null, Vector3.zero, Quaternion.identity) }));
            var nan = SolverColliderShape.Sphere(1, new Vector3(float.NaN, 0f, 0f), 1f);
            Assert.Throws<System.ArgumentException>(() => core.SetColliders(new[] { nan }));
        }

        // Signed distance of a point to an analytic shape in solver space.
        internal static float AnalyticDistance(SolverColliderShape s, Vector3 p)
        {
            Vector3 local = Quaternion.Inverse(s.rotation) * (p - s.position);
            switch (s.type)
            {
                case ColliderShapeType.Sphere:
                    return local.magnitude - s.size.x;
                case ColliderShapeType.Capsule:
                    local.y -= Mathf.Clamp(local.y, -s.size.y, s.size.y);
                    return local.magnitude - s.size.x;
                case ColliderShapeType.Box:
                    return BoxDistance(local, s.size);
                default:
                    return local.y;
            }
        }

        static float BoxDistance(Vector3 p, Vector3 halfExtents)
        {
            var q = new Vector3(Mathf.Abs(p.x) - halfExtents.x, Mathf.Abs(p.y) - halfExtents.y,
                Mathf.Abs(p.z) - halfExtents.z);
            var outside = new Vector3(Mathf.Max(q.x, 0f), Mathf.Max(q.y, 0f), Mathf.Max(q.z, 0f));
            return outside.magnitude + Mathf.Min(Mathf.Max(q.x, Mathf.Max(q.y, q.z)), 0f);
        }

        // Distance from a point to the nearest edge of a cube with the given half size, in the cube's frame.
        static float DistanceToEdges(Vector3 p, float half)
        {
            float best = float.MaxValue;
            for (int axis = 0; axis < 3; axis++)
            {
                // Edges parallel to this axis sit at (+-half, +-half) in the other two coordinates.
                float a = Mathf.Abs(p[(axis + 1) % 3]) - half;
                float b = Mathf.Abs(p[(axis + 2) % 3]) - half;
                float along = Mathf.Max(Mathf.Abs(p[axis]) - half, 0f);
                best = Mathf.Min(best, Mathf.Sqrt(a * a + b * b + along * along));
            }
            return best;
        }

        static float Range(System.Random random, float extent) => (float)((random.NextDouble() * 2.0 - 1.0) * extent);
    }
}
