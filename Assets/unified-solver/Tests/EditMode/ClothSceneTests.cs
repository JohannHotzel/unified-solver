using NUnit.Framework;
using UnityEditor;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Phase 4 acceptance scenes: a flag in the wind (Flex Fig. 17) and cloth draped over the bunny (Small Steps
    /// Fig. 1). Bounds are derived in the comments before the first run.
    /// </summary>
    public class ClothSceneTests
    {
        const float G = 9.81f;
        const string BunnySdfPath = "Assets/unified-solver/Samples/Models/StanfordBunny_Sdf.asset";

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        // A 1.5 x 1 m flag (31 x 21 particles, 0.2 kg/m^2, inextensible with tethers, self-collision) hangs from a
        // vertical pole along its left edge, its top at 2 m, turned 10 degrees about the pole so that the wind is
        // not exactly in its plane (a perfectly aligned flag feels no force and has nothing to break the symmetry).
        // Drag and lift 0.6 kg/m^3 (half the air density times a coefficient of 1), 32 substeps, 6 s.
        //
        // Substeps: at rest an inextensible edge that carries the force F keeps a residual stretch of about F h^2 w
        // per substep (the next constraints and collisions move its particles again). Next to the top pin the
        // hanging flag pulls with about 2 N on edge particles of 0.25 g (w = 4000/kg), so 10 % of the 5 cm edge
        // needs h < 7.9e-4 s, at least 21 substeps. (A first run at 16 substeps stretched that edge by 18 %.)
        //
        // In an 8 m/s wind along +x the dynamic pressure on a tilted patch (up to 0.6 * 64 = 38 Pa) is ~20 times the
        // weight per area (2 N/m^2), so the flag streams downwind: averaged over the last 3 s its centroid is more
        // than 0.35 of its length (0.525 m) downwind of the pole (a flag held out flat has 0.5). It flutters: the
        // middle of the free edge moves out of plane with a standard deviation of at least 1 cm. Without wind the
        // flag folds down against the pole and its centroid stays below 0.525 m. Throughout: no NaN, no edge longer
        // than 1.1 x its rest length, no particle faster than 3 x the wind speed.
        // The second pair of cases is the configuration of the sample scene, with the same bounds.
        [TestCase(8f, 1f / 60f, 32, 1)]
        [TestCase(0f, 1f / 60f, 32, 1)]
        [TestCase(8f, 0.02f, 30, 2)]
        [TestCase(0f, 0.02f, 30, 2)]
        public void Flag_StreamsAndFluttersOnlyInTheWind(float windSpeed, float timeStep, int substeps,
            int iterations)
        {
            var settings = SolverTestUtility.Settings(substeps, iterations);
            settings.timeStep = timeStep;
            settings.gravity = new Vector3(0f, -G, 0f);
            settings.wind = new Vector3(windSpeed, 0f, 0f);
            settings.groundPlane = true;
            settings.particleRadius = 0.02f;
            settings.maxParticles = 1024;
            using var core = new SolverCore(settings);

            const float length = 1.5f;
            Mesh grid = ClothMeshes.Grid(length, 1f, 30, 20);
            ClothTopology topology = ClothTopology.FromMesh(grid);
            Object.DestroyImmediate(grid);
            // Upright in the XY plane with the pole edge at x = 0, then turned about the pole (the y axis).
            Matrix4x4 meshToSolver = Matrix4x4.Rotate(Quaternion.Euler(0f, -10f, 0f)) *
                Matrix4x4.TRS(new Vector3(0.5f * length, 1.5f, 0f), Quaternion.Euler(-90f, 0f, 0f), Vector3.one);
            Vector3[] rest = Transform(meshToSolver, topology.Positions);
            var pinned = new System.Collections.Generic.List<int>();
            for (int i = 0; i < rest.Length; i++)
            {
                if (Mathf.Abs(rest[i].x) < 1e-4f && Mathf.Abs(rest[i].z) < 1e-4f)
                    pinned.Add(i);
            }
            Assert.That(pinned.Count, Is.EqualTo(21), "setup");
            int freeEdge = Closest(rest, Quaternion.Euler(0f, -10f, 0f) * new Vector3(length, 1.5f, 0f));

            ClothSettings cloth = ClothSettings.Default;
            cloth.drag = 0.6f;
            cloth.lift = 0.6f;
            using var flag = new ClothInstance(core, topology, meshToSolver, cloth, pinned);

            var all = new ParticleState[core.ParticleCapacity];
            int steps = Mathf.RoundToInt(6f / timeStep);
            float centroidSum = 0f;
            float zSum = 0f, zSquareSum = 0f;
            int samples = 0;
            float maxStrain = 0f, maxSpeed = 0f;
            for (int step = 0; step < steps; step++)
            {
                core.Step();
                if (step % 5 != 4)
                    continue;

                core.ReadParticles(all);
                float centroid = 0f;
                for (int i = 0; i < rest.Length; i++)
                {
                    ParticleState p = all[flag.Slots[i]];
                    Assert.That(float.IsFinite(p.position.x + p.position.y + p.position.z), "NaN");
                    centroid += p.position.x;
                    maxSpeed = Mathf.Max(maxSpeed, p.velocity.magnitude);
                }
                maxStrain = Mathf.Max(maxStrain, MaxStrain(topology, rest, all, flag.Slots));
                if (step >= steps / 2)
                {
                    centroidSum += centroid / rest.Length;
                    float z = all[flag.Slots[freeEdge]].position.z;
                    zSum += z;
                    zSquareSum += z * z;
                    samples++;
                }
            }

            float meanCentroid = centroidSum / samples;
            float zMean = zSum / samples;
            float flutter = Mathf.Sqrt(Mathf.Max(zSquareSum / samples - zMean * zMean, 0f));
            TestContext.WriteLine($"wind {windSpeed} m/s: centroid {meanCentroid:F3} m downwind, free edge out of " +
                $"plane {zMean:F3} +- {flutter:F3} m, max edge strain {maxStrain:F3}, max speed {maxSpeed:F2} m/s");
            Assert.That(maxStrain, Is.LessThanOrEqualTo(0.1f), "stretch");
            Assert.That(maxSpeed, Is.LessThan(3f * 8f), "speed");
            if (windSpeed > 0f)
            {
                Assert.That(meanCentroid, Is.GreaterThan(0.35f * length), "streaming");
                Assert.That(flutter, Is.GreaterThanOrEqualTo(0.01f), "flutter");
            }
            else
            {
                Assert.That(meanCentroid, Is.LessThan(0.35f * length), "hanging");
            }
        }

        // A 2.5 m square of cloth (51 x 51 particles, r = 0.025 m, 0.2 kg/m^2, inextensible, self-collision, air
        // drag 0.6 kg/m^3) falls from 0.3 m above the bunny SDF (1.49 m tall) and drapes over it, 48 substeps, 6 s.
        // Viscous damping 2/s stands in for the internal friction of real fabric, which the solver does not model:
        // without it the hanging corners swing on for more than 12 s, slowed only by quadratic air drag. With it
        // their swing decays like e^(-t) and is below 5 mm/s after 6 s.
        //
        // Substeps: the cloth hangs on the ear tips; an inextensible edge that carries the force F keeps a residual
        // stretch of about F h^2 w per substep because the collision has the last word. With about 9 N there and
        // 0.5 g particles that is 10 % at 32 substeps and 4.4 % at 48. (First run: 16 substeps, no damping, edges at
        // the ears stretched by 18 % and the corners still moved at 0.17 m/s after 6 s.)
        // Bounds after 6 s: every particle is outside the bunny by at least r - cell/2 (the SDF collider bound of
        // phase 3; cell = 0.023 m) and above the ground by r - 1 mm; the cloth has come to rest (speed below
        // 0.05 m/s); no edge is longer than 1.1 x its rest length; it hangs on the bunny (highest particle no lower
        // than 0.1 m below the bunny's top); and self-collision holds: fewer than 0.5 % of the particles have a
        // particle that is not a mesh neighbour (rest distance >= 1.1 x 2r) closer than r.
        // The second case is the configuration of the sample scene, with the same bounds. Two iterations in half the
        // substeps, because with one a fold can keep fluttering by 0.5 mm at about 12 Hz, whatever the time step: of
        // six start positions a few millimetres apart, 48 substeps of 1/60 s came to rest from two, 60 substeps of
        // 0.02 s from three and 30 substeps with 2 iterations from five.
        [TestCase(1f / 60f, 48, 1)]
        [TestCase(0.02f, 30, 2)]
        public void Cloth_DrapesOverTheBunny(float timeStep, int substeps, int iterations)
        {
            var sdf = AssetDatabase.LoadAssetAtPath<SolverSdf>(BunnySdfPath);
            Assert.That(sdf, Is.Not.Null, "bunny SDF asset");

            var settings = SolverTestUtility.Settings(substeps, iterations);
            settings.timeStep = timeStep;
            settings.gravity = new Vector3(0f, -G, 0f);
            settings.damping = 2f;
            settings.groundPlane = true;
            settings.particleRadius = 0.025f;
            settings.maxParticles = 4096;
            using var core = new SolverCore(settings);
            float r = settings.particleRadius;

            const float scale = 0.003f;
            var bunnyPosition = new Vector3(0f, 0.7427f, 0f);
            core.SetColliders(new[] { SolverColliderShape.FromSdf(1, sdf, bunnyPosition, Quaternion.identity, scale) });
            float cell = sdf.CellSize * scale;
            float bunnyTop = BunnyTop(sdf, bunnyPosition, scale);
            TestContext.WriteLine($"bunny top {bunnyTop:F3} m, cell {cell:F4} m");

            Mesh grid = ClothMeshes.Grid(2.5f, 2.5f, 50, 50);
            ClothTopology topology = ClothTopology.FromMesh(grid);
            Object.DestroyImmediate(grid);
            Matrix4x4 meshToSolver = Matrix4x4.Translate(new Vector3(0f, bunnyTop + 0.3f, 0f));
            Vector3[] rest = Transform(meshToSolver, topology.Positions);
            ClothSettings clothSettings = ClothSettings.Default;
            clothSettings.drag = 0.6f;
            using var cloth = new ClothInstance(core, topology, meshToSolver, clothSettings, new int[0]);

            int steps = Mathf.RoundToInt(6f / timeStep);
            for (int step = 0; step < steps; step++)
                core.Step();

            var all = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(all);
            int n = rest.Length;
            var x = new Vector3[n];
            float minSdf = float.PositiveInfinity, minY = float.PositiveInfinity, highest = float.NegativeInfinity;
            float maxSpeed = 0f;
            for (int i = 0; i < n; i++)
            {
                ParticleState p = all[cloth.Slots[i]];
                Assert.That(float.IsFinite(p.position.x + p.position.y + p.position.z), "NaN");
                x[i] = p.position;
                minSdf = Mathf.Min(minSdf, SampleSdf(sdf, (p.position - bunnyPosition) / scale) * scale);
                minY = Mathf.Min(minY, p.position.y);
                highest = Mathf.Max(highest, p.position.y);
                maxSpeed = Mathf.Max(maxSpeed, p.velocity.magnitude);
            }
            float maxStrain = MaxStrain(topology, rest, all, cloth.Slots);

            float filter = 1.1f * 2f * r;
            int overlapping = 0;
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j < n; j++)
                {
                    if (i == j || (rest[i] - rest[j]).sqrMagnitude < filter * filter)
                        continue;
                    if ((x[i] - x[j]).sqrMagnitude < r * r)
                    {
                        overlapping++;
                        break;
                    }
                }
            }

            TestContext.WriteLine($"closest to the bunny {minSdf:F4} m, lowest {minY:F4} m, highest {highest:F3} m, " +
                $"max speed {maxSpeed:F3} m/s, max edge strain {maxStrain:F3}, overlapping {overlapping} of {n}");
            Assert.That(minSdf, Is.GreaterThanOrEqualTo(r - 0.5f * cell), "inside the bunny");
            Assert.That(minY, Is.GreaterThanOrEqualTo(r - 1e-3f), "below the ground");
            Assert.That(maxSpeed, Is.LessThan(0.05f), "not at rest");
            Assert.That(maxStrain, Is.LessThanOrEqualTo(0.1f), "stretch");
            Assert.That(highest, Is.GreaterThanOrEqualTo(bunnyTop - 0.1f), "slid off");
            Assert.That(overlapping, Is.LessThan(0.005f * n), "self-collision");
        }

        static float BunnyTop(SolverSdf sdf, Vector3 position, float scale)
        {
            Vector3Int res = sdf.Resolution;
            float top = float.NegativeInfinity;
            for (int z = 0; z < res.z; z++)
            for (int y = 0; y < res.y; y++)
            for (int x = 0; x < res.x; x++)
            {
                if (sdf[x, y, z] <= 0f)
                    top = Mathf.Max(top, position.y + scale * sdf.SamplePosition(x, y, z).y);
            }
            return top;
        }

        // Trilinear interpolation like the shader; outside the grid the distance to the grid box is added.
        static float SampleSdf(SolverSdf sdf, Vector3 local)
        {
            Vector3 g = (local - sdf.BoundsMin) / sdf.CellSize;
            Vector3Int res = sdf.Resolution;
            Vector3 max = (Vector3)(res - Vector3Int.one);
            Vector3 clamped = Vector3.Max(Vector3.zero, Vector3.Min(g, max));
            float outside = (g - clamped).magnitude * sdf.CellSize;
            int x0 = Mathf.Min((int)clamped.x, res.x - 2);
            int y0 = Mathf.Min((int)clamped.y, res.y - 2);
            int z0 = Mathf.Min((int)clamped.z, res.z - 2);
            float fx = clamped.x - x0, fy = clamped.y - y0, fz = clamped.z - z0;
            float c00 = Mathf.Lerp(sdf[x0, y0, z0], sdf[x0 + 1, y0, z0], fx);
            float c10 = Mathf.Lerp(sdf[x0, y0 + 1, z0], sdf[x0 + 1, y0 + 1, z0], fx);
            float c01 = Mathf.Lerp(sdf[x0, y0, z0 + 1], sdf[x0 + 1, y0, z0 + 1], fx);
            float c11 = Mathf.Lerp(sdf[x0, y0 + 1, z0 + 1], sdf[x0 + 1, y0 + 1, z0 + 1], fx);
            return Mathf.Lerp(Mathf.Lerp(c00, c10, fy), Mathf.Lerp(c01, c11, fy), fz) + outside;
        }

        static float MaxStrain(ClothTopology topology, Vector3[] rest, ParticleState[] all, int[] slots)
        {
            float max = 0f;
            foreach (Vector2Int e in topology.Edges)
            {
                float l0 = Vector3.Distance(rest[e.x], rest[e.y]);
                float l = Vector3.Distance(all[slots[e.x]].position, all[slots[e.y]].position);
                max = Mathf.Max(max, l / l0 - 1f);
            }
            return max;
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
