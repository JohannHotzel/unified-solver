using System.Collections.Generic;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver.Tests
{
    /// <summary>Neighbour lists of the hash grid, compared with a brute-force search on the CPU.</summary>
    public class NeighborGridTests
    {
        const int Capacity = 4096;
        const float SearchRadius = 0.125f;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        // Two dense clusters: one around the origin, one thousands of metres away at negative coordinates. The grid
        // has no bounds, so both must be handled the same way. Slots are sparse, phases and masses mixed.
        [Test]
        public void NeighborLists_MatchBruteForce()
        {
            var random = new System.Random(3);
            var positions = new Vector4[Capacity];
            var phases = new int[Capacity];
            var active = new List<int>();

            for (int slot = 0; slot < Capacity; slot++)
            {
                if (slot % 3 == 1)
                    continue;  // never active: the grid must only see active slots
                Vector3 center = slot % 2 == 0 ? Vector3.zero : new Vector3(-5000f, -3000f, -7000f);
                var p = center + new Vector3(Range(random, 0.8f), Range(random, 0.8f), Range(random, 0.8f));
                float inverseMass = random.NextDouble() < 0.1 ? 0f : 1f;
                int flags = random.NextDouble() < 0.5 ? ParticlePhase.SelfCollide : 0;
                positions[slot] = new Vector4(p.x, p.y, p.z, inverseMass);
                phases[slot] = ParticlePhase.Make(random.Next(0, 3), flags);
                active.Add(slot);
            }
            for (int slot = 0; slot < Capacity; slot++)
            {
                if (slot % 3 == 1)
                    positions[slot] = Vector4.zero;  // inactive slots sit inside the first cluster
            }

            (uint[] neighbors, uint[] counts) = BuildOnGpu(positions, phases, active.ToArray());

            int pairs = 0;
            int maxCount = 0;
            foreach (int i in active)
            {
                var found = new HashSet<int>();
                int count = (int)counts[i];
                Assert.That(count, Is.LessThanOrEqualTo(NeighborGrid.MaxNeighbors),
                    "test density too high: the list of slot {0} overflowed", i);
                for (int k = 0; k < count; k++)
                {
                    int j = (int)neighbors[i * NeighborGrid.MaxNeighbors + k];
                    Assert.That(found.Add(j), Is.True, $"slot {j} listed twice for slot {i}");
                    Assert.That(Expected(positions, phases, i, j, 1.0001f), Is.True,
                        $"slot {j} is no neighbour of slot {i}");
                }

                foreach (int j in active)
                {
                    if (j != i && Expected(positions, phases, i, j, 0.9999f))
                        Assert.That(found.Contains(j), Is.True, $"slot {j} missing from the list of slot {i}");
                }

                pairs += count;
                maxCount = Mathf.Max(maxCount, count);
            }

            TestContext.WriteLine($"{active.Count} particles, {pairs} listed neighbours, at most {maxCount} per particle");
            Assert.That(pairs, Is.GreaterThan(active.Count), "test setup has too few neighbours to be meaningful");
        }

        [Test]
        public void CrowdedParticle_ReportsTheTrueCount()
        {
            const int crowd = 100;
            var positions = new Vector4[Capacity];
            var phases = new int[Capacity];
            var active = new int[crowd];
            for (int i = 0; i < crowd; i++)
            {
                positions[i] = new Vector4(0.001f * i, 0f, 0f, 1f);
                phases[i] = ParticlePhase.Make(0, ParticlePhase.SelfCollide);
                active[i] = i;
            }

            (_, uint[] counts) = BuildOnGpu(positions, phases, active);

            for (int i = 0; i < crowd; i++)
                Assert.That(counts[i], Is.EqualTo(crowd - 1));
        }

        // Pair rule of BuildNeighbors with the squared search radius scaled by `scale`: inside the radius, not both
        // kinematic, and phases that collide (different groups, or both self-colliding).
        static bool Expected(Vector4[] positions, int[] phases, int i, int j, float scale)
        {
            Vector3 d = (Vector3)positions[i] - (Vector3)positions[j];
            if (d.sqrMagnitude >= SearchRadius * SearchRadius * scale)
                return false;
            if (positions[i].w <= 0f && positions[j].w <= 0f)
                return false;
            bool differentGroups = ParticlePhase.Group(phases[i]) != ParticlePhase.Group(phases[j]);
            bool bothSelfCollide = ParticlePhase.HasFlags(phases[i], ParticlePhase.SelfCollide) &&
                ParticlePhase.HasFlags(phases[j], ParticlePhase.SelfCollide);
            return differentGroups || bothSelfCollide;
        }

        static (uint[] neighbors, uint[] counts) BuildOnGpu(Vector4[] positions, int[] phases, int[] active)
        {
            var positionBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, Capacity, 16);
            var phaseBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, Capacity, sizeof(int));
            var activeBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, Capacity, sizeof(uint));
            var restBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, Capacity, 16);
            var grid = new NeighborGrid(Capacity);
            var cmd = new CommandBuffer();
            try
            {
                positionBuffer.SetData(positions);
                phaseBuffer.SetData(phases);
                activeBuffer.SetData(active);
                restBuffer.SetData(new Vector4[Capacity]);
                grid.RecordBuild(cmd, positionBuffer, phaseBuffer, restBuffer, activeBuffer, active.Length,
                    SearchRadius, 0f);
                Graphics.ExecuteCommandBuffer(cmd);

                var neighbors = new uint[Capacity * NeighborGrid.MaxNeighbors];
                var counts = new uint[Capacity];
                grid.Neighbors.GetData(neighbors);
                grid.NeighborCounts.GetData(counts);
                return (neighbors, counts);
            }
            finally
            {
                cmd.Release();
                grid.Dispose();
                activeBuffer.Release();
                restBuffer.Release();
                phaseBuffer.Release();
                positionBuffer.Release();
            }
        }

        static float Range(System.Random random, float extent) => (float)(random.NextDouble() * extent);
    }
}
