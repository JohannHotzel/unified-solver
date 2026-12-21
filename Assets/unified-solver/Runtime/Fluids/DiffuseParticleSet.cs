using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>
    /// A diffuse particle (Flex §7.2.1): a point without mass that the fluid carries along, drawn as smoke. It
    /// moves with the velocity of the fluid around it and, away from any fluid, relaxes towards the wind. The layout
    /// matches <c>DiffuseParticle</c> in Fluids.compute.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct DiffuseParticle
    {
        /// <summary>Position in solver space.</summary>
        public Vector3 position;

        /// <summary>Seconds since it was emitted. The renderer grows and fades smoke with it.</summary>
        public float age;

        /// <summary>Velocity in solver space; the fluid sets it in every step.</summary>
        public Vector3 velocity;

        /// <summary>Seconds it lives. It is dead once its age reaches this.</summary>
        public float lifetime;

        public const int Stride = 32;

        public DiffuseParticle(Vector3 position, Vector3 velocity, float lifetime, float age = 0f)
        {
            this.position = position;
            this.velocity = velocity;
            this.lifetime = lifetime;
            this.age = age;
        }

        public bool IsAlive => age < lifetime;
    }

    /// <summary>
    /// GPU pool of the diffuse particles: a ring that new particles fill in order of emission, so when it is full
    /// they replace the oldest. Emitted particles wait on the CPU until the next upload, which goes through a staging
    /// buffer and WriteDiffuseParticles (a partial SetBufferData into the ring lost the GPU's writes on Metal).
    /// AdvectDiffuse in Fluids.compute moves them once per step.
    /// </summary>
    sealed class DiffuseParticleSet : IDisposable
    {
        readonly List<DiffuseParticle> pending = new();
        DiffuseParticle[] upload = Array.Empty<DiffuseParticle>();
        GraphicsBuffer staging;
        int cursor;
        double lastDeath = double.NegativeInfinity;

        public DiffuseParticleSet(int capacity)
        {
            Capacity = capacity;
            // A pool of 0 still binds a buffer; its single entry is dead.
            Buffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, Mathf.Max(capacity, 1),
                DiffuseParticle.Stride) { name = "UnifiedSolver.DiffuseParticles" };
            Buffer.SetData(new DiffuseParticle[Mathf.Max(capacity, 1)]);
        }

        public int Capacity { get; }

        public GraphicsBuffer Buffer { get; }

        /// <summary>Particles emitted so far, also those that were replaced or never fit.</summary>
        public long EmittedCount { get; private set; }

        public int PendingCount => pending.Count;

        /// <summary>
        /// Queues particles for the next upload. <paramref name="now"/> is the simulated time they are emitted at,
        /// to know until when any of them may live.
        /// </summary>
        public void Emit(ReadOnlySpan<DiffuseParticle> particles, double now)
        {
            foreach (DiffuseParticle p in particles)
            {
                if (!IsFinite(p.position) || !IsFinite(p.velocity) || !float.IsFinite(p.age) ||
                    !float.IsFinite(p.lifetime))
                    throw new ArgumentException("diffuse particles must be finite", nameof(particles));
                EmittedCount++;
                if (Capacity == 0 || !(p.age < p.lifetime))
                    continue;
                pending.Add(p);
                lastDeath = Math.Max(lastDeath, now + (p.lifetime - p.age));
            }
        }

        /// <summary>Whether a particle emitted so far may still be alive at simulated time <paramref name="time"/>.</summary>
        public bool MayBeAlive(double time) => time < lastDeath || pending.Count > 0;

        /// <summary>
        /// Writes the queued particles into the ring with <paramref name="writeKernel"/> of
        /// <paramref name="shader"/> (WriteDiffuseParticles in Fluids.compute). Returns whether anything was recorded.
        /// </summary>
        public bool RecordUpload(CommandBuffer cmd, ComputeShader shader, int writeKernel)
        {
            int n = pending.Count;
            if (n == 0)
                return false;
            // More than fit: only the newest survive, as if the older ones had been replaced.
            int skip = Math.Max(0, n - Capacity);
            int count = n - skip;
            if (upload.Length < count)
            {
                upload = new DiffuseParticle[Mathf.NextPowerOfTwo(count)];
                staging?.Release();
                staging = new GraphicsBuffer(GraphicsBuffer.Target.Structured, upload.Length, DiffuseParticle.Stride)
                    { name = "UnifiedSolver.DiffuseWrites" };
            }
            pending.CopyTo(skip, upload, 0, count);
            pending.Clear();
            cursor = (cursor + skip) % Capacity;

            cmd.SetBufferData(staging, upload, 0, 0, count);
            cmd.SetComputeBufferParam(shader, writeKernel, ShaderIds.DiffuseWrites, staging);
            cmd.SetComputeBufferParam(shader, writeKernel, ShaderIds.DiffuseParticles, Buffer);
            cmd.SetComputeIntParam(shader, ShaderIds.DiffuseWriteCount, count);
            cmd.SetComputeIntParam(shader, ShaderIds.DiffuseWriteStart, cursor);
            cmd.SetComputeIntParam(shader, ShaderIds.DiffuseCapacity, Capacity);
            cmd.DispatchCompute(shader, writeKernel, SolverShaders.GroupCount(count), 1, 1);
            cursor = (cursor + count) % Capacity;
            return true;
        }

        public void Dispose()
        {
            Buffer.Release();
            staging?.Release();
        }

        static bool IsFinite(Vector3 v) => float.IsFinite(v.x) && float.IsFinite(v.y) && float.IsFinite(v.z);
    }
}
