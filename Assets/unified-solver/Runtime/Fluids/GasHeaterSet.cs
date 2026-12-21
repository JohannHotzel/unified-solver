using System;
using System.Runtime.InteropServices;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>A box in solver space that heats the gas inside it to <see cref="temperature"/>.</summary>
    public struct SolverGasHeaterShape
    {
        public Vector3 center;
        public Vector3 halfExtents;
        public Quaternion rotation;

        /// <summary>Temperature of the gas inside, 0 (cold) to 1 (hot).</summary>
        public float temperature;

        public SolverGasHeaterShape(Vector3 center, Vector3 halfExtents, Quaternion rotation, float temperature = 1f)
        {
            this.center = center;
            this.halfExtents = halfExtents;
            this.rotation = rotation;
            this.temperature = temperature;
        }
    }

    /// <summary>GPU side of the heaters (UpdateGasTemperatures in Fluids.compute).</summary>
    sealed class GasHeaterSet : IDisposable
    {
        [StructLayout(LayoutKind.Sequential)]
        struct GpuHeater
        {
            public Vector4 center;       // w temperature
            public Vector4 halfExtents;
            public Vector4 rotation;
        }

        const int GpuHeaterStride = 48;

        GpuHeater[] heatersCpu = new GpuHeater[4];
        bool dirty;

        public GasHeaterSet()
        {
            Buffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, heatersCpu.Length, GpuHeaterStride)
                { name = "UnifiedSolver.GasHeaters" };
        }

        public int Count { get; private set; }

        public GraphicsBuffer Buffer { get; private set; }

        public void Set(ReadOnlySpan<SolverGasHeaterShape> shapes)
        {
            if (heatersCpu.Length < shapes.Length)
            {
                heatersCpu = new GpuHeater[Mathf.NextPowerOfTwo(shapes.Length)];
                Buffer.Release();
                Buffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, heatersCpu.Length, GpuHeaterStride)
                    { name = "UnifiedSolver.GasHeaters" };
            }
            for (int i = 0; i < shapes.Length; i++)
            {
                SolverGasHeaterShape s = shapes[i];
                if (!IsFinite(s.center) || !IsFinite(s.halfExtents) || !float.IsFinite(s.temperature))
                    throw new ArgumentException($"heater {i} is not finite", nameof(shapes));
                Quaternion q = s.rotation.normalized;
                heatersCpu[i] = new GpuHeater
                {
                    center = new Vector4(s.center.x, s.center.y, s.center.z, Mathf.Clamp01(s.temperature)),
                    halfExtents = new Vector4(Mathf.Abs(s.halfExtents.x), Mathf.Abs(s.halfExtents.y),
                        Mathf.Abs(s.halfExtents.z), 0f),
                    rotation = new Vector4(q.x, q.y, q.z, q.w),
                };
            }
            Count = shapes.Length;
            dirty = true;
        }

        /// <summary>Uploads changed heaters with the next frame's commands.</summary>
        public void RecordUpload(UnityEngine.Rendering.CommandBuffer cmd)
        {
            if (!dirty || Count == 0)
                return;
            dirty = false;
            cmd.SetBufferData(Buffer, heatersCpu, 0, 0, Count);
        }

        public void Dispose() => Buffer.Release();

        static bool IsFinite(Vector3 v) => float.IsFinite(v.x) && float.IsFinite(v.y) && float.IsFinite(v.z);
    }
}
