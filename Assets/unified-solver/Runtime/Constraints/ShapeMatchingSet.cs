using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>
    /// Shape matching constraints of rigid, soft and plastic bodies (ShapeMatching.compute). The body id is the
    /// index of its entry and of its state on the GPU, which therefore never moves: removed bodies leave an empty
    /// entry that the next add reuses. The static data (particles, rest offsets, material) is rebuilt on change; the
    /// state (pose, plastic deformation) lives on the GPU only and is written once when a body is added.
    /// Also owns the per-particle distance field of Flex §5.1 that the contacts read.
    /// </summary>
    sealed class ShapeMatchingSet : IDisposable
    {
        /// <summary>float4 per body state, mirrors BODY_STATE_STRIDE in Bodies.hlsl.</summary>
        public const int StateStride = 12;

        const int FlagSoft = 1;
        const int FlagPlastic = 2;

        [StructLayout(LayoutKind.Sequential)]
        struct GpuBody
        {
            public int particleStart;
            public int particleCount;
            public float compliance;
            public float plasticYield;
            public float plasticCreep;
            public float plasticMax;
            public float sphereMoment;
            public int flags;
            public Vector4 restCenter;
            public Vector4 restMomentA;
            public Vector4 restMomentB;
            public Vector4 restResidue;
        }

        const int GpuBodyStride = 96;

        sealed class Entry
        {
            public int[] slots;
            public Vector4[] restOffsets;
            public ShapeMatchingProperties properties;
            public Vector3 restCenter;
            public Vector4 restMomentA;
            public Vector4 restMomentB;
            public Vector3 restResidue;
            public float sphereMoment;
        }

        readonly int particleCapacity;
        readonly ComputeShader kernels;
        readonly int copyKernel;
        readonly List<Entry> bodies = new();
        readonly Stack<int> freeIds = new();
        readonly Vector4[] particleSdf;
        readonly int[] particleBodies;
        readonly List<(int id, Vector4[] state)> pendingStates = new();
        readonly List<GraphicsBuffer> retired = new();
        bool topologyDirty;
        bool particleDataDirty;
        GpuBody[] gpuBodies = Array.Empty<GpuBody>();
        int particleTotal;

        public ShapeMatchingSet(int particleCapacity, ComputeShader kernels, int copyKernel)
        {
            this.particleCapacity = particleCapacity;
            this.kernels = kernels;
            this.copyKernel = copyKernel;
            particleSdf = new Vector4[particleCapacity];
            particleBodies = new int[particleCapacity];
            ParticleSdf = new GraphicsBuffer(GraphicsBuffer.Target.Structured, particleCapacity, 16)
                { name = "UnifiedSolver.ParticleSdf" };
            ParticleSdf.SetData(particleSdf);
            ParticleBodies = new GraphicsBuffer(GraphicsBuffer.Target.Structured, particleCapacity, sizeof(int))
                { name = "UnifiedSolver.ParticleBodies" };
            ParticleBodies.SetData(particleBodies);
            AllocateTopologyBuffers(1, 1);
            States = new GraphicsBuffer(GraphicsBuffer.Target.Structured, 64 * StateStride, 16)
                { name = "UnifiedSolver.BodyStates" };
            States.SetData(new Vector4[States.count]);
            BodyContacts = CreateContactCounters(64);
        }

        public int Count => bodies.Count - freeIds.Count;

        /// <summary>Highest body id + 1: the number of thread groups of a dispatch (empty entries return early).</summary>
        public int IdRange => bodies.Count;

        public int ParticleCount => particleTotal;

        public GraphicsBuffer Bodies { get; private set; }

        public GraphicsBuffer BodyParticles { get; private set; }

        public GraphicsBuffer RestOffsets { get; private set; }

        /// <summary>Scratch, one float4 per body particle: its deviation from its previous goal, see
        /// ShapeMatching.compute.</summary>
        public GraphicsBuffer Deviations { get; private set; }

        /// <summary><see cref="StateStride"/> float4 per body id, see Bodies.hlsl.</summary>
        public GraphicsBuffer States { get; private set; }

        /// <summary>Two uint per body id: its particles in contact with other particles and its contacts with shapes
        /// and the ground in the current iteration, counted before the contacts are solved and reset by shape
        /// matching (see BodyContacts.hlsl).</summary>
        public GraphicsBuffer BodyContacts { get; private set; }

        /// <summary>
        /// float4 per particle slot: unit gradient of the body's distance field in rest space and the signed
        /// distance in w. w &lt; 0 marks a particle with a field; plain particles hold zero.
        /// </summary>
        public GraphicsBuffer ParticleSdf { get; }

        /// <summary>int per particle slot: body id + 1, 0 for particles of no body.</summary>
        public GraphicsBuffer ParticleBodies { get; }

        /// <param name="slots">Particles of the body. Each may belong to one body only.</param>
        /// <param name="restPositions">Rest shape in rest space.</param>
        /// <param name="masses">Particle masses, the inverse of what was written to the particles.</param>
        /// <param name="sdf">Empty, or per particle the rest-space gradient and signed distance (w &lt; 0).</param>
        /// <param name="restToSolver">Pose of the rest space in solver space, where the particles were written.</param>
        /// <param name="particleRadius">Radius for the moment of each particle sphere.</param>
        public int Add(ReadOnlySpan<int> slots, ReadOnlySpan<Vector3> restPositions, ReadOnlySpan<float> masses,
            ReadOnlySpan<Vector4> sdf, ShapeMatchingProperties properties, Vector3 position, Quaternion rotation,
            float particleRadius)
        {
            int n = slots.Length;
            if (n == 0)
                throw new ArgumentException("a body needs particles", nameof(slots));
            if (restPositions.Length != n || masses.Length != n)
                throw new ArgumentException("slots, rest positions and masses must have the same length");
            if (sdf.Length != 0 && sdf.Length != n)
                throw new ArgumentException("the distance field needs one value per particle, or none", nameof(sdf));
            properties.Validate();
            float rotationLength = Mathf.Sqrt(Quaternion.Dot(rotation, rotation));
            if (!(Mathf.Abs(rotationLength - 1f) < 1e-3f) || !IsFinite(position))
                throw new ArgumentException("the pose needs a finite position and a unit rotation");
            rotation = new Quaternion(rotation.x / rotationLength, rotation.y / rotationLength,
                rotation.z / rotationLength, rotation.w / rotationLength);

            double totalMass = 0.0;
            var weighted = new Vector3d();
            for (int i = 0; i < n; i++)
            {
                int slot = slots[i];
                if ((uint)slot >= (uint)particleCapacity)
                    throw new ArgumentOutOfRangeException(nameof(slots), slot, "particle slot out of range");
                if (particleBodies[slot] != 0)
                    throw new ArgumentException($"particle slot {slot} already belongs to a body", nameof(slots));
                if (!(masses[i] > 0f) || !float.IsFinite(masses[i]))
                    throw new ArgumentException($"mass {i} must be positive and finite", nameof(masses));
                if (!IsFinite(restPositions[i]))
                    throw new ArgumentException($"rest position {i} is not finite", nameof(restPositions));
                if (sdf.Length != 0 && !(IsFinite(sdf[i]) && sdf[i].w < 0f))
                    throw new ArgumentException($"distance field value {i} must be finite and negative", nameof(sdf));
                totalMass += masses[i];
                weighted.Add(restPositions[i], masses[i]);
            }
            var unique = new HashSet<int>();
            foreach (int slot in slots)
            {
                if (!unique.Add(slot))
                    throw new ArgumentException($"particle slot {slot} is listed twice", nameof(slots));
            }

            Vector3 center = weighted.Divide(totalMass);
            var offsets = new Vector4[n];
            double xx = 0, yy = 0, zz = 0, xy = 0, xz = 0, yz = 0;
            // The float offsets do not sum to exactly zero: their mass-weighted mean, about 1e-9 m, would shift
            // every goal by that much in every substep. A drift of e per substep becomes a velocity of e / h that
            // keeps growing (3 mm/s after 2 s at 960 substeps/s for a body at rest), so the kernel subtracts it.
            var residue = new Vector3d();
            for (int i = 0; i < n; i++)
            {
                Vector3 r = restPositions[i] - center;
                offsets[i] = r;
                residue.Add(r, masses[i]);
                double m = masses[i];
                xx += m * r.x * r.x;
                yy += m * r.y * r.y;
                zz += m * r.z * r.z;
                xy += m * r.x * r.y;
                xz += m * r.x * r.z;
                yz += m * r.y * r.z;
            }

            var entry = new Entry
            {
                slots = slots.ToArray(),
                restOffsets = offsets,
                properties = properties,
                restCenter = center,
                restMomentA = new Vector4((float)xx, (float)yy, (float)zz, (float)xy),
                restMomentB = new Vector4((float)xz, (float)yz, (float)totalMass, 0f),
                restResidue = residue.Divide(totalMass),
                sphereMoment = (float)(totalMass * particleRadius * particleRadius / 5.0),
            };

            int id;
            if (freeIds.Count > 0)
            {
                id = freeIds.Pop();
                bodies[id] = entry;
            }
            else
            {
                id = bodies.Count;
                bodies.Add(entry);
            }

            for (int i = 0; i < n; i++)
            {
                particleBodies[slots[i]] = id + 1;
                particleSdf[slots[i]] = sdf.Length != 0 ? sdf[i] : Vector4.zero;
            }

            // Initial state: the given pose, no plastic deformation.
            Vector3 c = position + rotation * center;
            var state = new Vector4[StateStride];
            state[0] = new Vector4(rotation.x, rotation.y, rotation.z, rotation.w);
            state[1] = c;
            state[2] = new Vector4(1f, 0f, 0f, 0f);
            state[3] = new Vector4(0f, 1f, 0f, 0f);
            state[4] = new Vector4(0f, 0f, 1f, 0f);
            Matrix4x4 m4 = Matrix4x4.TRS(position, rotation, Vector3.one);
            state[5] = new Vector4(m4.m00, m4.m01, m4.m02, m4.m03);
            state[6] = new Vector4(m4.m10, m4.m11, m4.m12, m4.m13);
            state[7] = new Vector4(m4.m20, m4.m21, m4.m22, m4.m23);
            // state[8] and state[9], the carried rounding errors, start at zero.
            // state[10] and state[11]: inverse mass, inverse inertia of the point masses in solver space and the
            // stiffness of the shape matching update, for the contacts before the first solve. A soft body starts
            // as if it were made of free particles; the first solve writes its stiffness.
            Matrix4x4 inverseInertia = InverseInertia(xx, yy, zz, xy, xz, yz, rotation);
            state[10] = new Vector4(inverseInertia.m00, inverseInertia.m11, inverseInertia.m22, (float)(1.0 / totalMass));
            state[11] = new Vector4(inverseInertia.m01, inverseInertia.m02, inverseInertia.m12,
                properties.IsSoft ? 0f : 1f);
            pendingStates.Add((id, state));

            topologyDirty = true;
            particleDataDirty = true;
            return id;
        }

        public void Remove(int id)
        {
            Entry entry = Get(id);
            foreach (int slot in entry.slots)
            {
                particleBodies[slot] = 0;
                particleSdf[slot] = Vector4.zero;
            }
            bodies[id] = null;
            freeIds.Push(id);
            pendingStates.RemoveAll(p => p.id == id);
            topologyDirty = true;
            particleDataDirty = true;
        }

        public bool Contains(int id) => (uint)id < (uint)bodies.Count && bodies[id] != null;

        public ShapeMatchingProperties GetProperties(int id) => Get(id).properties;

        public void SetProperties(int id, ShapeMatchingProperties properties)
        {
            properties.Validate();
            Get(id).properties = properties;
            topologyDirty = true;
        }

        public int[] GetSlots(int id) => Get(id).slots;

        /// <summary>Id of the body a particle belongs to, or -1.</summary>
        public int BodyOf(int slot) => particleBodies[slot] - 1;

        /// <summary>Reads the state of a body back from the GPU. Synchronous: for tests and tools.</summary>
        public BodyState ReadState(int id)
        {
            CheckUploaded(id);
            var data = new Vector4[StateStride];
            States.GetData(data, 0, id * StateStride, StateStride);
            return Decode(data, 0);
        }

        /// <summary>Reads the states of several bodies with one transfer. Synchronous: for tests and tools.</summary>
        public void ReadStates(ReadOnlySpan<int> ids, Span<BodyState> destination)
        {
            if (destination.Length < ids.Length)
                throw new ArgumentException("destination is shorter than ids", nameof(destination));
            foreach (int id in ids)
                CheckUploaded(id);
            var data = new Vector4[bodies.Count * StateStride];
            States.GetData(data, 0, 0, data.Length);
            for (int i = 0; i < ids.Length; i++)
                destination[i] = Decode(data, ids[i] * StateStride);
        }

        void CheckUploaded(int id)
        {
            Get(id);
            if (pendingStates.Exists(p => p.id == id))
                throw new InvalidOperationException("the body has not been uploaded yet; simulate or step first");
        }

        static BodyState Decode(Vector4[] data, int offset)
        {
            var matrix = Matrix4x4.identity;
            matrix.SetRow(0, data[offset + 5]);
            matrix.SetRow(1, data[offset + 6]);
            matrix.SetRow(2, data[offset + 7]);
            Vector4 q = data[offset];
            return new BodyState
            {
                rotation = new Quaternion(q.x, q.y, q.z, q.w),
                centerOfMass = data[offset + 1],
                restToSolver = matrix,
            };
        }

        /// <summary>Records the upload of changed bodies. Returns true if commands were recorded.</summary>
        public bool RecordUpload(CommandBuffer cmd)
        {
            bool recorded = false;
            if (topologyDirty)
            {
                RebuildTopology(cmd);
                topologyDirty = false;
                recorded = true;
            }
            if (particleDataDirty)
            {
                cmd.SetBufferData(ParticleSdf, particleSdf);
                cmd.SetBufferData(ParticleBodies, particleBodies);
                particleDataDirty = false;
                recorded = true;
            }
            if (pendingStates.Count > 0)
            {
                EnsureStateCapacity(cmd, bodies.Count);
                foreach ((int id, Vector4[] state) in pendingStates)
                    cmd.SetBufferData(States, state, 0, id * StateStride, StateStride);
                pendingStates.Clear();
                recorded = true;
            }
            return recorded;
        }

        public void Dispose()
        {
            Bodies?.Release();
            BodyParticles?.Release();
            RestOffsets?.Release();
            Deviations?.Release();
            States?.Release();
            BodyContacts?.Release();
            ParticleSdf.Release();
            ParticleBodies.Release();
            foreach (GraphicsBuffer buffer in retired)
                buffer.Release();
            retired.Clear();
        }

        /// <summary>Releases buffers replaced by the last upload, once its commands were submitted.</summary>
        public void ReleaseRetiredBuffers()
        {
            foreach (GraphicsBuffer buffer in retired)
                buffer.Release();
            retired.Clear();
        }

        Entry Get(int id)
        {
            if (!Contains(id))
                throw new ArgumentOutOfRangeException(nameof(id), id, "body does not exist");
            return bodies[id];
        }

        void RebuildTopology(CommandBuffer cmd)
        {
            int range = Math.Max(bodies.Count, 1);
            if (gpuBodies.Length < range)
                gpuBodies = new GpuBody[Mathf.NextPowerOfTwo(range)];
            Array.Clear(gpuBodies, 0, gpuBodies.Length);

            var particleData = new List<int>();
            var offsetData = new List<Vector4>();
            for (int id = 0; id < bodies.Count; id++)
            {
                Entry entry = bodies[id];
                if (entry == null)
                    continue;
                ShapeMatchingProperties p = entry.properties;
                gpuBodies[id] = new GpuBody
                {
                    particleStart = particleData.Count,
                    particleCount = entry.slots.Length,
                    compliance = p.compliance,
                    plasticYield = p.plasticYield,
                    plasticCreep = p.plasticCreep,
                    plasticMax = p.plasticMax,
                    sphereMoment = entry.sphereMoment,
                    flags = (p.IsSoft ? FlagSoft : 0) | (p.IsPlastic ? FlagPlastic : 0),
                    restCenter = entry.restCenter,
                    restMomentA = entry.restMomentA,
                    restMomentB = entry.restMomentB,
                    restResidue = entry.restResidue,
                };
                particleData.AddRange(entry.slots);
                offsetData.AddRange(entry.restOffsets);
            }
            particleTotal = particleData.Count;

            AllocateTopologyBuffers(range, Math.Max(particleData.Count, 1));
            cmd.SetBufferData(Bodies, gpuBodies, 0, 0, range);
            if (particleData.Count > 0)
            {
                cmd.SetBufferData(BodyParticles, particleData);
                cmd.SetBufferData(RestOffsets, offsetData);
            }
        }

        void AllocateTopologyBuffers(int bodyCount, int particles)
        {
            if (Bodies == null || Bodies.count < bodyCount)
            {
                Bodies?.Release();
                Bodies = new GraphicsBuffer(GraphicsBuffer.Target.Structured, Mathf.NextPowerOfTwo(bodyCount),
                    GpuBodyStride) { name = "UnifiedSolver.Bodies" };
            }
            if (BodyParticles == null || BodyParticles.count < particles)
            {
                BodyParticles?.Release();
                RestOffsets?.Release();
                Deviations?.Release();
                int capacity = Mathf.NextPowerOfTwo(particles);
                BodyParticles = new GraphicsBuffer(GraphicsBuffer.Target.Structured, capacity, sizeof(int))
                    { name = "UnifiedSolver.BodyParticles" };
                RestOffsets = new GraphicsBuffer(GraphicsBuffer.Target.Structured, capacity, 16)
                    { name = "UnifiedSolver.BodyRestOffsets" };
                Deviations = new GraphicsBuffer(GraphicsBuffer.Target.Structured, capacity, 16)
                    { name = "UnifiedSolver.BodyDeviations" };
            }
        }

        // Grows the state buffer, copying the states of existing bodies on the GPU. The old buffer is still used by
        // the recorded copy, so it is released after the command buffer was submitted.
        void EnsureStateCapacity(CommandBuffer cmd, int bodyCount)
        {
            int needed = bodyCount * StateStride;
            if (States.count >= needed)
                return;

            GraphicsBuffer old = States;
            States = new GraphicsBuffer(GraphicsBuffer.Target.Structured,
                Mathf.NextPowerOfTwo(bodyCount) * StateStride, 16) { name = "UnifiedSolver.BodyStates" };
            cmd.SetComputeBufferParam(kernels, copyKernel, ShaderIds.SourceStates, old);
            cmd.SetComputeBufferParam(kernels, copyKernel, ShaderIds.BodyStates, States);
            cmd.SetComputeIntParam(kernels, ShaderIds.CopyCount, old.count);
            cmd.DispatchCompute(kernels, copyKernel, SolverShaders.GroupCount(old.count), 1, 1);
            retired.Add(old);
            // The counters hold nothing between iterations, so a zeroed buffer replaces them.
            retired.Add(BodyContacts);
            BodyContacts = CreateContactCounters(States.count / StateStride);
        }

        // R I^-1 R^T for the inertia I = (1 + 1e-4) tr(B) 1 - B of the point masses with second moment B, as
        // ShapeMatching.compute computes it; zero for a single particle.
        static Matrix4x4 InverseInertia(double xx, double yy, double zz, double xy, double xz, double yz,
            Quaternion rotation)
        {
            double trace = xx + yy + zz;
            if (!(trace > 0.0))
                return Matrix4x4.zero;
            double k = (1.0 + 1e-4) * trace;
            var inertia = Matrix4x4.identity;
            inertia.m00 = (float)(k - xx);
            inertia.m11 = (float)(k - yy);
            inertia.m22 = (float)(k - zz);
            inertia.m01 = inertia.m10 = (float)-xy;
            inertia.m02 = inertia.m20 = (float)-xz;
            inertia.m12 = inertia.m21 = (float)-yz;
            Matrix4x4 r = Matrix4x4.Rotate(rotation);
            return r * inertia.inverse * r.transpose;
        }

        GraphicsBuffer CreateContactCounters(int bodyCapacity)
        {
            var buffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, 2 * bodyCapacity, sizeof(uint))
                { name = "UnifiedSolver.BodyContacts" };
            buffer.SetData(new uint[2 * bodyCapacity]);
            return buffer;
        }

        static bool IsFinite(Vector3 v) => float.IsFinite(v.x) && float.IsFinite(v.y) && float.IsFinite(v.z);

        static bool IsFinite(Vector4 v) => IsFinite((Vector3)v) && float.IsFinite(v.w);

        struct Vector3d
        {
            double x, y, z;

            public void Add(Vector3 v, float weight)
            {
                x += (double)v.x * weight;
                y += (double)v.y * weight;
                z += (double)v.z * weight;
            }

            public Vector3 Divide(double d) => new((float)(x / d), (float)(y / d), (float)(z / d));
        }
    }
}
