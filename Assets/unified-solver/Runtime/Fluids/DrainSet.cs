using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>A box in solver space that removes the fluid particles entering it.</summary>
    public struct SolverDrainShape
    {
        public Vector3 center;
        public Vector3 halfExtents;
        public Quaternion rotation;

        public SolverDrainShape(Vector3 center, Vector3 halfExtents, Quaternion rotation)
        {
            this.center = center;
            this.halfExtents = halfExtents;
            this.rotation = rotation;
        }
    }

    /// <summary>
    /// GPU side of the drains (DrainParticles in Fluids.compute): the boxes, the list of drained particles and its
    /// asynchronous read back, like the broken constraints of <see cref="DistanceConstraintSet"/>.
    /// </summary>
    sealed class DrainSet : IDisposable
    {
        /// <summary>Particles drained per frame at most; more are drained in the following frames.</summary>
        public const int ListCapacity = 8192;

        [StructLayout(LayoutKind.Sequential)]
        struct GpuDrain
        {
            public Vector4 center;
            public Vector4 halfExtents;
            public Vector4 rotation;
        }

        const int GpuDrainStride = 48;
        static readonly uint[] Zero = { 0u };

        readonly Queue<(AsyncGPUReadbackRequest request, int epoch)> pendingReadbacks = new();
        GpuDrain[] drainsCpu = new GpuDrain[4];
        bool dirty;

        public DrainSet()
        {
            DrainBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, drainsCpu.Length, GpuDrainStride)
                { name = "UnifiedSolver.Drains" };
            DrainedList = new GraphicsBuffer(GraphicsBuffer.Target.Structured, 1 + ListCapacity, sizeof(uint))
                { name = "UnifiedSolver.DrainedList" };
            DrainedList.SetData(Zero);
        }

        public int Count { get; private set; }

        public GraphicsBuffer DrainBuffer { get; private set; }

        /// <summary>[0] number of drained particles, then their slots.</summary>
        public GraphicsBuffer DrainedList { get; }

        /// <summary>Number of drain passes recorded so far; see <see cref="SolverCore"/>.</summary>
        public int Epoch { get; private set; }

        public bool HasPendingReadbacks => pendingReadbacks.Count > 0;

        public void Set(ReadOnlySpan<SolverDrainShape> shapes)
        {
            if (drainsCpu.Length < shapes.Length)
            {
                drainsCpu = new GpuDrain[Mathf.NextPowerOfTwo(shapes.Length)];
                DrainBuffer.Release();
                DrainBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, drainsCpu.Length, GpuDrainStride)
                    { name = "UnifiedSolver.Drains" };
            }
            for (int i = 0; i < shapes.Length; i++)
            {
                SolverDrainShape s = shapes[i];
                if (!IsFinite(s.center) || !IsFinite(s.halfExtents))
                    throw new ArgumentException($"drain {i} is not finite", nameof(shapes));
                Quaternion q = s.rotation;
                float norm = Mathf.Sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
                q = norm > 1e-6f && float.IsFinite(norm)
                    ? new Quaternion(q.x / norm, q.y / norm, q.z / norm, q.w / norm)
                    : Quaternion.identity;
                drainsCpu[i] = new GpuDrain
                {
                    center = s.center,
                    halfExtents = new Vector4(Mathf.Abs(s.halfExtents.x), Mathf.Abs(s.halfExtents.y),
                        Mathf.Abs(s.halfExtents.z), 0f),
                    rotation = new Vector4(q.x, q.y, q.z, q.w),
                };
            }
            Count = shapes.Length;
            dirty = true;
        }

        /// <summary>Uploads changed boxes and clears the list for the drain pass that follows.</summary>
        public void RecordBeginPass(CommandBuffer cmd)
        {
            if (dirty && Count > 0)
                cmd.SetBufferData(DrainBuffer, drainsCpu, 0, 0, Count);
            dirty = false;
            cmd.SetBufferData(DrainedList, Zero, 0, 0, 1);
            Epoch++;
        }

        /// <summary>Requests the read back of the pass recorded last; call after the command buffer was executed.</summary>
        public void RequestReadback() => pendingReadbacks.Enqueue((AsyncGPUReadback.Request(DrainedList), Epoch));

        /// <summary>
        /// Hands the slots of every finished read back to <paramref name="drained"/>, with the epoch of its pass,
        /// oldest first. With <paramref name="wait"/> it waits for all pending read backs.
        /// </summary>
        public void ProcessReadbacks(bool wait, Action<int, int> drained)
        {
            while (pendingReadbacks.Count > 0)
            {
                (AsyncGPUReadbackRequest request, int epoch) = pendingReadbacks.Peek();
                if (!request.done)
                {
                    if (!wait)
                        return;
                    request.WaitForCompletion();
                }
                pendingReadbacks.Dequeue();
                if (request.hasError)
                    continue;
                var data = request.GetData<uint>();
                int count = (int)Math.Min(data[0], (uint)ListCapacity);
                for (int i = 0; i < count; i++)
                    drained((int)data[1 + i], epoch);
            }
        }

        public void Dispose()
        {
            foreach ((AsyncGPUReadbackRequest request, int _) in pendingReadbacks)
                request.WaitForCompletion();
            pendingReadbacks.Clear();
            DrainBuffer.Release();
            DrainedList.Release();
        }

        static bool IsFinite(Vector3 v) => float.IsFinite(v.x) && float.IsFinite(v.y) && float.IsFinite(v.z);
    }
}
