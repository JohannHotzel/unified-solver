using NUnit.Framework;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver.Tests
{
    /// <summary>The exclusive prefix sum behind the neighbour grid, compared with a CPU reference.</summary>
    public class GpuScanTests
    {
        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        // One element, one block minus one, exactly one block, one more than a block, and counts that need two and
        // three recursion levels.
        [TestCase(1)]
        [TestCase(511)]
        [TestCase(512)]
        [TestCase(513)]
        [TestCase(100000)]
        [TestCase(300000)]
        public void ExclusiveScan_MatchesCpu(int count)
        {
            uint[] input = RandomCounts(count, seed: count);
            uint[] result = Scan(input, count, capacity: count);

            uint sum = 0;
            for (int i = 0; i < count; i++)
            {
                if (result[i] != sum)
                    Assert.Fail($"element {i}: expected {sum}, got {result[i]}");
                sum += input[i];
            }
        }

        [Test]
        public void ScanOfAPrefix_LeavesTheRestUntouched()
        {
            const int capacity = 5000;
            const int count = 1234;
            uint[] input = RandomCounts(capacity, seed: 7);
            uint[] result = Scan(input, count, capacity);

            uint sum = 0;
            for (int i = 0; i < count; i++)
            {
                Assert.That(result[i], Is.EqualTo(sum), $"element {i}");
                sum += input[i];
            }
            for (int i = count; i < capacity; i++)
                Assert.That(result[i], Is.EqualTo(input[i]), $"element {i} lies behind the scanned range");
        }

        static uint[] RandomCounts(int count, int seed)
        {
            var random = new System.Random(seed);
            var values = new uint[count];
            for (int i = 0; i < count; i++)
                values[i] = (uint)random.Next(0, 9);
            return values;
        }

        static uint[] Scan(uint[] input, int count, int capacity)
        {
            var buffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, input.Length, sizeof(uint));
            var scan = new GpuScan(capacity);
            var cmd = new CommandBuffer();
            try
            {
                buffer.SetData(input);
                scan.RecordExclusiveScan(cmd, buffer, count);
                Graphics.ExecuteCommandBuffer(cmd);
                var result = new uint[input.Length];
                buffer.GetData(result);
                return result;
            }
            finally
            {
                cmd.Release();
                scan.Dispose();
                buffer.Release();
            }
        }
    }
}
