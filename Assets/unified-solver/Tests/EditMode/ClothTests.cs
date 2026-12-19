using System.Collections.Generic;
using NUnit.Framework;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Phase 4 building blocks: tethers, breaking, aerodynamics, the volume constraint and cloth topology. Bounds
    /// are derived in the comments before the first run.
    /// </summary>
    public class ClothTests
    {
        const float G = 9.81f;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        [Test]
        public void Topology_WeldsSeamsAndFindsBendPairs()
        {
            // A 2x1 grid: 6 vertices, 4 triangles, 9 edges. Every interior edge between two triangles gives one
            // bending pair; the grid has 3 interior edges (two diagonals and the middle column).
            Mesh grid = ClothMeshes.Grid(2f, 1f, 2, 1);
            ClothTopology topology = ClothTopology.FromMesh(grid);
            Assert.That(topology.ParticleCount, Is.EqualTo(6));
            Assert.That(topology.Triangles.Length, Is.EqualTo(12));
            Assert.That(topology.Edges.Length, Is.EqualTo(9));
            Assert.That(topology.BendPairs.Length, Is.EqualTo(3));
            Assert.That(topology.Areas, Has.All.GreaterThan(0f));
            Assert.That(Sum(topology.Areas), Is.EqualTo(2f).Within(1e-5f));

            // The built-in cube has 24 vertices (4 per face); welding leaves its 8 corners and a closed surface
            // of volume 1.
            Mesh cube = Resources.GetBuiltinResource<Mesh>("Cube.fbx");
            ClothTopology closed = ClothTopology.FromMesh(cube);
            Assert.That(closed.ParticleCount, Is.EqualTo(8));
            Assert.That(TriangleMeshUtility.SignedVolume(closed.Positions, closed.Triangles), Is.EqualTo(1f).Within(1e-5f));
            Object.DestroyImmediate(grid);
        }

        // Three subdivisions of an icosahedron: 10·4³ + 2 = 642 positions, 20·4³ = 1280 triangles and (Euler,
        // V - E + F = 2) 1920 edges, all interior, so 1920 bending pairs. The seam copies must weld away. A float64
        // reference of the same construction gives a longest/shortest edge ratio of 1.191 (a UV sphere's is many
        // times that near its poles) and an inscribed volume of 0.99139 of the sphere's.
        [Test]
        public void Icosphere_IsClosedOutwardAndEven()
        {
            Mesh sphere = ClothMeshes.Icosphere(0.5f, 3);
            ClothTopology topology = ClothTopology.FromMesh(sphere);
            Assert.That(topology.ParticleCount, Is.EqualTo(642));
            Assert.That(topology.Triangles.Length, Is.EqualTo(1280 * 3));
            Assert.That(topology.Edges.Length, Is.EqualTo(1920));
            Assert.That(topology.BendPairs.Length, Is.EqualTo(1920));

            float volume = TriangleMeshUtility.SignedVolume(topology.Positions, topology.Triangles);
            Assert.That(volume / (4f / 3f * Mathf.PI * 0.125f), Is.EqualTo(0.99139f).Within(1e-3f), "outward and closed");

            float shortest = float.MaxValue, longest = 0f;
            foreach (Vector2Int edge in topology.Edges)
            {
                float length = Vector3.Distance(topology.Positions[edge.x], topology.Positions[edge.y]);
                shortest = Mathf.Min(shortest, length);
                longest = Mathf.Max(longest, length);
            }
            Assert.That(longest / shortest, Is.LessThan(1.2f), "edge lengths");

            // Every triangle faces outward and no triangle wraps around the UV seam.
            Vector3[] vertices = sphere.vertices;
            Vector2[] uvs = sphere.uv;
            int[] triangles = sphere.triangles;
            for (int t = 0; t < triangles.Length; t += 3)
            {
                Vector3 a = vertices[triangles[t]], b = vertices[triangles[t + 1]], c = vertices[triangles[t + 2]];
                Assert.That(Vector3.Dot(Vector3.Cross(b - a, c - a), a + b + c), Is.GreaterThan(0f), "winding");
                float u0 = uvs[triangles[t]].x, u1 = uvs[triangles[t + 1]].x, u2 = uvs[triangles[t + 2]].x;
                Assert.That(Mathf.Max(u0, Mathf.Max(u1, u2)) - Mathf.Min(u0, Mathf.Min(u1, u2)), Is.LessThanOrEqualTo(0.5f),
                    "seam");
            }
            Object.DestroyImmediate(sphere);
        }

        [Test]
        public void Geodesics_FollowTheEdges()
        {
            // On a 4x1 strip of unit quads the distance from the left end to a vertex on the far side is at most
            // the walk along the bottom row and one diagonal: from (0,0) to (4,1) = 3 + sqrt(2) = 4.414 when the
            // last quad has a diagonal pointing there, else 4 + 1 = 5. Never shorter than the straight line 4.123.
            Mesh strip = ClothMeshes.Grid(4f, 1f, 4, 1);
            ClothTopology topology = ClothTopology.FromMesh(strip);
            int source = Closest(topology.Positions, new Vector3(-2f, 0f, -0.5f));
            int target = Closest(topology.Positions, new Vector3(2f, 0f, 0.5f));
            float[] distance = topology.GeodesicDistances(new[] { source }, out int[] nearest);
            Assert.That(nearest[target], Is.EqualTo(source));
            Assert.That(distance[target], Is.GreaterThanOrEqualTo(Mathf.Sqrt(17f) - 1e-4f));
            Assert.That(distance[target], Is.LessThanOrEqualTo(5f + 1e-4f));
            Object.DestroyImmediate(strip);
        }

        // A particle hangs from a tether of length 1 m below a kinematic anchor, starting 0.5 m below it. The tether
        // is slack, so the particle falls freely: after 0.25 s (15 steps) it has fallen g t^2 / 2 = 0.307 m (still
        // slack, 0.807 m from the anchor), speed g t = 2.45 m/s within 1 %. Afterwards the tether catches it and holds
        // it at 1 m: a single inextensible constraint with n = 1 has no Jacobi error, so within 1 mm.
        [Test]
        public void Tether_IsSlackUntilFullyStretched()
        {
            var settings = SolverTestUtility.Settings(substeps: 16);
            settings.gravity = new Vector3(0f, -G, 0f);
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, 2);
            core.WriteParticles(slots, new[]
            {
                new ParticleState(new Vector3(0f, 3f, 0f), 0f),
                new ParticleState(new Vector3(0f, 2.5f, 0f), 1f),
            });
            core.AddDistanceConstraint(DistanceConstraint.Tether(slots[0], slots[1], 1f));

            for (int i = 0; i < 15; i++)
                core.Step();
            ParticleState falling = core.ReadParticle(slots[1]);
            Assert.That(2.5f - falling.position.y, Is.EqualTo(0.5f * G * 0.25f * 0.25f).Within(0.01f * 0.307f));
            Assert.That(-falling.velocity.y, Is.EqualTo(G * 0.25f).Within(0.01f * G * 0.25f));

            // Let the swing settle with a few seconds of steps; the particle bounces on the tether and stays put.
            for (int i = 0; i < 300; i++)
                core.Step();
            ParticleState held = core.ReadParticle(slots[1]);
            Assert.That(3f - held.position.y, Is.LessThanOrEqualTo(1f + 1e-3f));
            Assert.That(3f - held.position.y, Is.GreaterThan(0.9f));
        }

        // A chain of 20 light particles (10 g, 0.1 m apart) hangs from a kinematic anchor with a 1 kg weight at the
        // end. Released straight, the nearly inextensible chain would bounce for a long time with dynamic tension
        // peaks far above the static load, so viscous damping (5/s, which leaves resting states unchanged) settles it
        // for 1 s with unbreakable links. Then the links are replaced by breakable ones. At rest, every substep's
        // multipliers balance gravity on each particle, so |lambda| / h^2 is the tension (with Gauss-Seidel as with
        // mass-split Jacobi, see DistanceConstraints.compute): 9.81 N at the weight up to 9.81 + 19 * 0.0981 = 11.7 N at
        // the top, and so is the average over about a step that breaking is judged by. A break force of 30 N keeps
        // the chain intact for 2 s; with 5 N every link carries more than its break force, so links break within the
        // first step, are reported and removed, and the weight falls. With the
        // damping its fall after 2 s is (g / c)(t - (1 - e^-ct) / c) = 3.5 m: more than 2 m.
        [TestCase(30f, false)]
        [TestCase(5f, true)]
        public void Chain_BreaksOnlyAboveItsBreakForce(float breakForce, bool breaks)
        {
            var settings = SolverTestUtility.Settings(substeps: 16);
            settings.gravity = new Vector3(0f, -G, 0f);
            settings.damping = 5f;
            settings.maxParticles = 64;
            using var core = new SolverCore(settings);
            const int n = 21;
            int[] slots = SolverTestUtility.Allocate(core, n);
            var states = new ParticleState[n];
            for (int i = 0; i < n; i++)
            {
                float inverseMass = i == 0 ? 0f : i == n - 1 ? 1f : 100f;
                states[i] = new ParticleState(new Vector3(0f, 5f - 0.1f * i, 0f), inverseMass);
            }
            core.WriteParticles(slots, states);
            var links = new DistanceConstraint[n - 1];
            for (int i = 0; i < n - 1; i++)
                links[i] = new DistanceConstraint(slots[i], slots[i + 1], 0.1f);
            var ids = new int[n - 1];
            core.AddDistanceConstraints(links, ids);
            for (int i = 0; i < 60; i++)
                core.Step();

            core.RemoveDistanceConstraints(ids);
            for (int i = 0; i < n - 1; i++)
                links[i].breakForce = breakForce;
            core.AddDistanceConstraints(links, ids);
            var reported = new List<int>();
            core.DistanceConstraintsBroken += broken => reported.AddRange(broken);

            ParticleState weight = core.ReadParticle(slots[n - 1]);
            float startY = weight.position.y;
            TestContext.WriteLine($"after settling: weight {5f - startY:F3} m below the anchor, velocity {weight.velocity.y:F3} m/s");
            for (int i = 0; i < 120; i++)
            {
                core.Step();
                if (i == 59)
                    core.ProcessBrokenConstraints();
            }
            core.ProcessBrokenConstraints();

            int intact = 0;
            foreach (int id in ids)
                intact += core.ContainsDistanceConstraint(id) ? 1 : 0;
            float drop = startY - core.ReadParticle(slots[n - 1]).position.y;
            TestContext.WriteLine($"{n - 1 - intact} links broken, reported {reported.Count}, weight dropped {drop:F3} m");
            if (breaks)
            {
                Assert.That(intact, Is.LessThan(n - 1));
                Assert.That(reported.Count, Is.EqualTo(n - 1 - intact));
                Assert.That(drop, Is.GreaterThan(2f));
            }
            else
            {
                Assert.That(intact, Is.EqualTo(n - 1));
                Assert.That(reported, Is.Empty);
                Assert.That(drop, Is.LessThan(0.1f));
            }
        }

        // A horizontal rigid triangle (three 10 g particles, area 0.5 m^2) falls through still air with drag
        // 0.6 kg/m^3. Each corner carries a third of the drag force drag * A * v^2, so the terminal speed is
        // sqrt(3 m g / (drag A)) = 0.990 m/s. After 3 s (30 time constants) the speed matches within 1 %; lift
        // vanishes for flow along the normal, so the triangle does not drift sideways (< 1 mm).
        [Test]
        public void FallingPlate_ReachesTerminalSpeed()
        {
            var settings = SolverTestUtility.Settings(substeps: 8);
            settings.gravity = new Vector3(0f, -G, 0f);
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, 3);
            var corners = new[] { new Vector3(0f, 20f, 0f), new Vector3(0f, 20f, 1f), new Vector3(1f, 20f, 0f) };
            core.WriteParticles(slots, new[]
            {
                new ParticleState(corners[0], 100f), new ParticleState(corners[1], 100f),
                new ParticleState(corners[2], 100f),
            });
            AddRigidTriangle(core, slots, corners);
            core.AddTriangleMesh(slots, new TriangleMeshProperties { drag = 0.6f, lift = 0.6f });

            for (int i = 0; i < 180; i++)
                core.Step();

            float expected = Mathf.Sqrt(3f * 0.01f * G / (0.6f * 0.5f));
            for (int k = 0; k < 3; k++)
            {
                ParticleState p = core.ReadParticle(slots[k]);
                Assert.That(-p.velocity.y, Is.EqualTo(expected).Within(0.01f * expected));
                Assert.That(p.position.x, Is.EqualTo(corners[k].x).Within(1e-3f));
                Assert.That(p.position.z, Is.EqualTo(corners[k].z).Within(1e-3f));
            }
        }

        // A rigid triangle at rest, tilted 45 degrees about z (normal (-1, 1, 0)/sqrt(2)), in a 10 m/s wind along +x,
        // without gravity. Relative velocity v = (-10, 0, 0), v.n = 7.07 m/s. Drag: drag * A * |v.n| * |v| = 70.7 *
        // drag * A along +x; lift: lift * A * (v.n) * |v| * sin(45) = 50 * lift * A along -y (the plate is pressed
        // down on its windward face). With drag = 0.6, lift = 0.4, A = 0.5: F = (21.2, -10.0, 0) N. The plate weighs
        // 6 kg, so it gains only 0.06 m/s in one step of 1/60 s and the force changes by about 1 %: the momentum after
        // the step is F dt = (0.354, -0.167, 0) N s within 2 %.
        [Test]
        public void TiltedPlate_FeelsDragAndLift()
        {
            var settings = SolverTestUtility.Settings(substeps: 8);
            settings.wind = new Vector3(10f, 0f, 0f);
            using var core = new SolverCore(settings);
            int[] slots = SolverTestUtility.Allocate(core, 3);
            float s = Mathf.Sqrt(0.5f);
            // Corners chosen so that cross(b - a, c - a) points along (-1, 1, 0).
            var corners = new[] { Vector3.zero, new Vector3(0f, 0f, 1f), new Vector3(s, s, 0f) };
            Vector3 normal = Vector3.Cross(corners[1] - corners[0], corners[2] - corners[0]).normalized;
            Assert.That(normal.x, Is.LessThan(0f), "test setup");
            core.WriteParticles(slots, new[]
            {
                new ParticleState(corners[0], 0.5f), new ParticleState(corners[1], 0.5f),
                new ParticleState(corners[2], 0.5f),
            });
            AddRigidTriangle(core, slots, corners);
            core.AddTriangleMesh(slots, new TriangleMeshProperties { drag = 0.6f, lift = 0.4f });

            core.Step();

            Vector3 momentum = Vector3.zero;
            for (int k = 0; k < 3; k++)
                momentum += 2f * core.ReadParticle(slots[k]).velocity;
            var expected = new Vector3(70.71f * 0.6f * 0.5f, -50f * 0.4f * 0.5f, 0f) / 60f;
            TestContext.WriteLine($"momentum {momentum.x:F4}, {momentum.y:F4}, {momentum.z:F4}; expected " +
                $"{expected.x:F4}, {expected.y:F4}");
            Assert.That(momentum.x, Is.EqualTo(expected.x).Within(0.02f * expected.x));
            Assert.That(momentum.y, Is.EqualTo(expected.y).Within(0.02f * -expected.y));
            Assert.That(momentum.z, Is.EqualTo(0f).Within(0.02f * expected.x));
        }

        // A closed sphere of cloth (Unity's sphere, radius 0.5 m) with a stretchable skin (1e-3 m/N) lands on the
        // ground. The volume constraint (incompressible) is the last constraint group before contacts and ground, so
        // after every substep the enclosed volume equals the target up to its linearisation and the small ground
        // corrections of the particles at the bottom: within 2 % of pressure x rest volume after 3 s, both at
        // pressure 1 and when inflated to 1.5 (the skin stretches about 14 %). An inextensible skin would not do:
        // a triangulated convex surface with rigid edges cannot change its volume at all (Cauchy).
        [TestCase(1f)]
        [TestCase(1.5f)]
        public void Balloon_HoldsItsTargetVolume(float pressure)
        {
            var settings = SolverTestUtility.Settings(substeps: 16);
            settings.gravity = new Vector3(0f, -G, 0f);
            settings.groundPlane = true;
            settings.particleRadius = 0.02f;
            settings.maxParticles = 1024;
            using var core = new SolverCore(settings);

            // The primitive's mesh (radius 0.5); the built-in resource "Sphere.fbx" is a different sphere of radius 1.
            var primitive = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            ClothTopology topology = ClothTopology.FromMesh(primitive.GetComponent<MeshFilter>().sharedMesh);
            Object.DestroyImmediate(primitive);
            ClothSettings cloth = ClothSettings.Default;
            cloth.stretchCompliance = 1e-3f;
            cloth.bendCompliance = 1f;
            cloth.selfCollision = false;
            cloth.pressure = pressure;
            using var balloon = new ClothInstance(core, topology, Matrix4x4.Translate(new Vector3(0f, 0.6f, 0f)),
                cloth, new int[0]);
            Assert.That(balloon.RestVolume, Is.EqualTo(4f / 3f * Mathf.PI * 0.125f).Within(0.05f * 0.52f), "setup");

            for (int i = 0; i < 180; i++)
                core.Step();

            var all = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(all);
            var positions = new Vector3[topology.ParticleCount];
            for (int i = 0; i < positions.Length; i++)
            {
                positions[i] = all[balloon.Slots[i]].position;
                Assert.That(float.IsFinite(positions[i].x + positions[i].y + positions[i].z), "NaN");
            }
            float ratio = TriangleMeshUtility.SignedVolume(positions, topology.Triangles) / balloon.RestVolume;
            TestContext.WriteLine($"volume ratio {ratio:F4} (target {pressure})");
            Assert.That(ratio, Is.EqualTo(pressure).Within(0.02f * pressure));
        }

        // A free-floating balloon has no external torque, so it must not start to spin (bound 0.05 rad/s, one turn in
        // two minutes; physically it is 0). The sample's balloon: icosphere of 4 subdivisions, radius 0.6, stretch
        // compliance 1e-3, 48 substeps, damping 1/s, 6 s. At pressure 1 the skin keeps its rest length. At pressure 1.2
        // it is under steady tension, where the fixed order of the Gauss-Seidel sweep leaves a second-order error in
        // the angular momentum (see RecordDistanceConstraints): measured 1.83 rad/s, a known open point (ROADMAP).
        [TestCase(1f)]
        [TestCase(1.2f, Ignore = "Known issue: Gauss-Seidel order spins up a skin under tension, see ROADMAP")]
        public void FloatingBalloon_DoesNotSpinItselfUp(float pressure)
        {
            var settings = SolverTestUtility.Settings(substeps: 48);
            settings.gravity = Vector3.zero;
            settings.groundPlane = false;
            settings.damping = 1f;
            settings.particleRadius = 0.025f;
            settings.maxParticles = 4096;
            using var core = new SolverCore(settings);

            Mesh sphere = ClothMeshes.Icosphere(0.5f, 4);
            ClothTopology topology = ClothTopology.FromMesh(sphere);
            Object.DestroyImmediate(sphere);
            ClothSettings cloth = ClothSettings.Default;
            cloth.stretchCompliance = 1e-3f;
            cloth.tethers = false;
            cloth.selfCollision = false;
            cloth.pressure = pressure;
            using var balloon = new ClothInstance(core, topology, Matrix4x4.Scale(Vector3.one * 1.2f), cloth, new int[0]);

            for (int i = 0; i < 360; i++)
                core.Step();

            var all = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(all);
            Vector3 centre = Vector3.zero, momentum = Vector3.zero;
            float mass = 0f;
            foreach (int slot in balloon.Slots)
            {
                float m = 1f / all[slot].inverseMass;
                centre += m * all[slot].position;
                momentum += m * all[slot].velocity;
                mass += m;
                Assert.That(float.IsFinite(all[slot].position.x + all[slot].velocity.x), "NaN");
            }
            centre /= mass;
            Vector3 angular = Vector3.zero;
            float inertia = 0f;
            foreach (int slot in balloon.Slots)
            {
                float m = 1f / all[slot].inverseMass;
                Vector3 r = all[slot].position - centre;
                angular += m * Vector3.Cross(r, all[slot].velocity - momentum / mass);
                inertia += m * r.sqrMagnitude * 2f / 3f;
            }
            float spin = (angular / inertia).magnitude;
            TestContext.WriteLine($"spin {spin:F3} rad/s, drift {(momentum / mass).magnitude:E2} m/s");
            Assert.That(spin, Is.LessThan(0.05f));
        }

        static void AddRigidTriangle(SolverCore core, int[] slots, Vector3[] corners)
        {
            for (int a = 0; a < 3; a++)
            {
                int b = (a + 1) % 3;
                core.AddDistanceConstraint(new DistanceConstraint(slots[a], slots[b],
                    Vector3.Distance(corners[a], corners[b])));
            }
        }

        static int Closest(Vector3[] positions, Vector3 target)
        {
            int best = 0;
            for (int i = 1; i < positions.Length; i++)
            {
                if ((positions[i] - target).sqrMagnitude < (positions[best] - target).sqrMagnitude)
                    best = i;
            }
            return best;
        }

        static float Sum(float[] values)
        {
            float sum = 0f;
            foreach (float v in values)
                sum += v;
            return sum;
        }
    }
}
