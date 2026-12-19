using NUnit.Framework;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Compliant constraints keep their physical meaning and give the same resting shape at different substep counts
    /// (XPBD Fig. 6, here with substeps instead of iterations as in Small Steps). Bounds are derived in the comments
    /// before the first run.
    /// </summary>
    public class HangingClothTests
    {
        const float G = 9.81f;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        // Ten 0.1 kg particles hang 0.1 m apart below a kinematic anchor at the origin, linked by constraints of
        // compliance 1e-3 m/N. Link k (from the top) carries the weight of the 11 - k particles below it, so the
        // chain stretches by alpha m g (10 + 9 + ... + 1) = 0.053955 m in total.
        //
        // Discrete equilibrium: at rest every substep predicts g h^2 of motion and one pass over the constraints must
        // take it back. Force balance fixes each dLambda_k to the weight below link k times h^2; the constraint update
        // then leaves a stretch dLambda_k (alpha~ + W_k), i.e. an effective compliance between alpha and
        // alpha + W_k h^2 (W_k = w_a + w_b <= 20 for the coloured Gauss-Seidel sweep; the exact fixed point of the
        // sweep at 16 substeps is 0.97 % above the physical stretch). At 16 substeps W h^2 / alpha = 2.2 %. Float32:
        // within 0.5 m of the origin a position is rounded to at most 6e-8 m, 0.6 % of the gravity step g h^2 of a
        // substep, which can bias the equilibrium by about that much either way. Damping 10/s takes the lowest mode
        // (omega about 15 rad/s) down by e^-15 in 3 s. Bound: 0.994 to 1.028 times the physical stretch. Plain
        // constraint averaging would divide the corrections of the interior particles by 2 and give almost twice
        // the stretch.
        //
        // (Designed first with 64 substeps at 1 to 2 m and a 0.5 % bound; that missed the float32 rounding, which at
        // 64 substeps is up to 9 % of a gravity step there: the stretch came out 0.57 % low. Hung 10 m from the
        // origin the same chain stretches by only 0.72 of the physical value, see the roadmap notes.)
        [Test]
        public void CompliantChain_StretchesByItsPhysicalCompliance()
        {
            var settings = SolverTestUtility.Settings(substeps: 16);
            settings.gravity = new Vector3(0f, -G, 0f);
            settings.damping = 10f;
            using var core = new SolverCore(settings);
            const int n = 11;
            const float alpha = 1e-3f;
            int[] slots = SolverTestUtility.Allocate(core, n);
            var states = new ParticleState[n];
            for (int i = 0; i < n; i++)
                states[i] = new ParticleState(new Vector3(0f, 0.5f - 0.1f * i, 0f), i == 0 ? 0f : 10f);
            core.WriteParticles(slots, states);
            for (int i = 0; i < n - 1; i++)
                core.AddDistanceConstraint(new DistanceConstraint(slots[i], slots[i + 1], 0.1f, alpha));

            for (int i = 0; i < 180; i++)
                core.Step();

            ParticleState end = core.ReadParticle(slots[n - 1]);
            float stretch = 0.5f - end.position.y - 1f;
            float expected = alpha * 0.1f * G * 55f;
            TestContext.WriteLine($"stretch {stretch:F6} m, physical {expected:F6} m, ratio {stretch / expected:F4}, " +
                $"end speed {end.velocity.magnitude:E2} m/s");
            Assert.That(stretch / expected, Is.InRange(0.994f, 1.028f));
        }

        // A 1 m square of cloth (11 x 11 particles, 0.1 m apart, 1 kg/m^2) hangs in a vertical plane from its two
        // top corners. Every stretch and bending constraint has compliance 0.02 m/N, so the cloth stretches visibly
        // (about 0.2 strain along a fully supported top edge, more near the corners), like the deliberately soft
        // cloth of XPBD Fig. 6. No constraint damping (it would bias the rest shape, see the chain above); viscous
        // damping 4/s settles it within 5 s (slowest mode above 3 rad/s, amplitude e^-10).
        //
        // As derived for the chain, the resting shape of the discrete scheme is the physical one with every
        // compliance raised by up to W_c h^2 (W_c = w_a + w_b in the coloured Gauss-Seidel sweep, n_a w_a + n_b w_b
        // with split masses for constraints solved with Jacobi), so its relative error is at most
        // eps_n = max W_c h_n^2 / alpha, computed below from the actual masses and counts with the larger, split
        // value, which bounds both. The shapes at 20 and 40
        // substeps therefore lie within (eps_n + eps_80) |x_80 - x_rest| <= 2 eps_n |x_80 - x_rest| (+ 1 mm) of the
        // shape at 80 substeps, particle by particle. The error falls with h^2, so the deviation at 40 substeps is
        // about a fifth of the one at 20 (bound: half, + 1 mm). All runs must have settled (max speed < 0.01 m/s).
        //
        // The cloth hangs around the origin. Float32 positions are rounded to their ulp every substep, and the
        // rounding becomes a random velocity kick of about ulp / (sqrt(12) h); the elastic modes integrate these
        // kicks until the damping c balances them, at about ulp / (sqrt(12) h) / sqrt(2 c h) per component. At 80
        // substeps and y between 1 and 2 m (ulp 1.2e-7 m) that is 4e-3 m/s, and the largest of 363 components
        // reached 0.011 m/s in a first run there; within 0.5 m of the origin the ulp is half as large. The jitter
        // in position is below 0.2 mm.
        [Test]
        public void HangingCloth_RestsInTheSameShapeAt20_40_80Substeps()
        {
            const float alpha = 0.02f;
            var cloth = ClothSettings.Default;
            cloth.arealDensity = 1f;
            cloth.stretchCompliance = alpha;
            cloth.bendCompliance = alpha;
            cloth.damping = 0f;
            cloth.tethers = false;
            cloth.selfCollision = false;

            Mesh grid = ClothMeshes.Grid(1f, 1f, 10, 10);
            ClothTopology topology = ClothTopology.FromMesh(grid);
            Object.DestroyImmediate(grid);
            // The grid lies in the XZ plane; turned upright its +z edge is on top at y = 0.5.
            Matrix4x4 meshToSolver = Matrix4x4.Rotate(Quaternion.Euler(-90f, 0f, 0f));

            Vector3[] rest = null;
            float maxW = 0f;
            var shapes = new Vector3[3][];
            int[] substeps = { 20, 40, 80 };
            for (int run = 0; run < 3; run++)
            {
                var settings = SolverTestUtility.Settings(substeps: substeps[run]);
                settings.gravity = new Vector3(0f, -G, 0f);
                settings.damping = 4f;
                settings.maxParticles = 256;
                using var core = new SolverCore(settings);
                rest ??= Transform(meshToSolver, topology.Positions);
                int[] pinned =
                    { Closest(rest, new Vector3(-0.5f, 0.5f, 0f)), Closest(rest, new Vector3(0.5f, 0.5f, 0f)) };
                Assert.That(rest[pinned[0]].y, Is.EqualTo(0.5f).Within(1e-5f), "setup");
                Assert.That(rest[pinned[1]].y, Is.EqualTo(0.5f).Within(1e-5f), "setup");
                using var instance = new ClothInstance(core, topology, meshToSolver, cloth, pinned);
                if (run == 0)
                    maxW = MaxSplitInverseMass(core, instance);

                for (int i = 0; i < 300; i++)
                    core.Step();

                var all = new ParticleState[core.ParticleCapacity];
                core.ReadParticles(all);
                shapes[run] = new Vector3[topology.ParticleCount];
                float maxSpeed = 0f;
                for (int i = 0; i < shapes[run].Length; i++)
                {
                    ParticleState p = all[instance.Slots[i]];
                    Assert.That(float.IsFinite(p.position.x + p.position.y + p.position.z), "NaN");
                    shapes[run][i] = p.position;
                    maxSpeed = Mathf.Max(maxSpeed, p.velocity.magnitude);
                }
                TestContext.WriteLine($"{substeps[run]} substeps: max speed {maxSpeed:E2} m/s, lowest point " +
                    $"{Lowest(shapes[run]):F4} m, max edge strain {MaxStrain(topology, rest, shapes[run]):F3}");
                Assert.That(maxSpeed, Is.LessThan(0.01f), "not settled");
            }

            float maxDisplacement = 0f;
            for (int i = 0; i < rest.Length; i++)
                maxDisplacement = Mathf.Max(maxDisplacement, (shapes[2][i] - rest[i]).magnitude);
            TestContext.WriteLine($"max W {maxW:F0} 1/kg, max displacement at 80 substeps {maxDisplacement:F4} m");

            var deviation = new float[2];
            for (int run = 0; run < 2; run++)
            {
                float h = 1f / 60f / substeps[run];
                float eps = maxW * h * h / alpha;
                int worst = 0;
                float worstRatio = 0f;
                for (int i = 0; i < rest.Length; i++)
                {
                    float d = (shapes[run][i] - shapes[2][i]).magnitude;
                    float bound = 2f * eps * (shapes[2][i] - rest[i]).magnitude + 1e-3f;
                    deviation[run] = Mathf.Max(deviation[run], d);
                    if (d / bound > worstRatio)
                    {
                        worstRatio = d / bound;
                        worst = i;
                    }
                }
                TestContext.WriteLine($"{substeps[run]} substeps: eps {eps:F4}, max deviation from 80 substeps " +
                    $"{deviation[run]:F5} m, largest deviation / bound {worstRatio:F3} (particle {worst})");
                Assert.That(worstRatio, Is.LessThanOrEqualTo(1f), $"{substeps[run]} substeps, particle {worst}");
            }
            Assert.That(deviation[1], Is.LessThanOrEqualTo(0.5f * deviation[0] + 1e-3f), "convergence");
        }

        // Largest W_c = n_a w_a + n_b w_b over the cloth's constraints (all of them are distance constraints here).
        static float MaxSplitInverseMass(SolverCore core, ClothInstance instance)
        {
            ClothTopology topology = instance.Topology;
            var counts = new int[topology.ParticleCount];
            foreach (Vector2Int e in topology.Edges)
            {
                counts[e.x]++;
                counts[e.y]++;
            }
            foreach (Vector2Int b in topology.BendPairs)
            {
                counts[b.x]++;
                counts[b.y]++;
            }

            var w = new float[topology.ParticleCount];
            for (int i = 0; i < w.Length; i++)
                w[i] = core.ReadParticle(instance.Slots[i]).inverseMass;

            float max = 0f;
            foreach (Vector2Int e in topology.Edges)
                max = Mathf.Max(max, counts[e.x] * w[e.x] + counts[e.y] * w[e.y]);
            foreach (Vector2Int b in topology.BendPairs)
                max = Mathf.Max(max, counts[b.x] * w[b.x] + counts[b.y] * w[b.y]);
            return max;
        }

        static float MaxStrain(ClothTopology topology, Vector3[] rest, Vector3[] shape)
        {
            float max = 0f;
            foreach (Vector2Int e in topology.Edges)
            {
                float l0 = Vector3.Distance(rest[e.x], rest[e.y]);
                max = Mathf.Max(max, Vector3.Distance(shape[e.x], shape[e.y]) / l0 - 1f);
            }
            return max;
        }

        static float Lowest(Vector3[] shape)
        {
            float min = float.PositiveInfinity;
            foreach (Vector3 p in shape)
                min = Mathf.Min(min, p.y);
            return min;
        }

        static Vector3[] Transform(Matrix4x4 m, Vector3[] points)
        {
            var result = new Vector3[points.Length];
            for (int i = 0; i < points.Length; i++)
                result[i] = m.MultiplyPoint3x4(points[i]);
            return result;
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
    }
}
