using System;
using System.Collections.Generic;
using System.Diagnostics;
using UnityEngine;
using UnityEngine.Profiling;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>
    /// The engine behind a <see cref="Solver"/> component. It owns the particle pool, the constraints and all GPU
    /// resources, and records one command buffer per frame. It needs no GameObject, so tests and tools can drive it
    /// directly. All positions are in solver space; keep it near the origin for float32 precision (Small Steps §7).
    /// </summary>
    public sealed class SolverCore : IDisposable
    {
        readonly SolverSettings settings;
        readonly FixedStepClock clock;
        readonly CommandBuffer commands;
        readonly Recorder gpuRecorder;
        readonly Stopwatch stopwatch = new();

        readonly ParticleAllocator allocator;
        readonly DistanceConstraintSet distanceConstraints;

        readonly ComputeShader particleKernels;
        readonly ComputeShader distanceKernels;
        readonly ComputeShader contactKernels;
        readonly ComputeShader colliderKernels;
        readonly ComputeShader triangleKernels;
        readonly ComputeShader shapeMatchingKernels;
        readonly int writeKernel;
        readonly int predictKernel;
        readonly int applyDeltasKernel;
        readonly int applyDisplacementsKernel;
        readonly int collideGroundKernel;
        readonly int updateVelocitiesKernel;
        readonly int solveColoredKernel;
        readonly int countDistanceKernel;
        readonly int solveDistanceKernel;
        readonly int countContactsKernel;
        readonly int solveContactsKernel;
        readonly int collideShapesKernel;
        readonly int countShapeContactsKernel;
        readonly int aerodynamicsKernel;
        readonly int normalsKernel;
        readonly int volumeGradientsKernel;
        readonly int volumeSolveKernel;
        readonly int volumeApplyKernel;
        readonly int shapeMatchKernel;

        readonly NeighborGrid grid;
        readonly ColliderSet colliders = new();
        readonly TriangleMeshSet triangleMeshes;
        readonly ShapeMatchingSet shapeMatching;
        readonly HashSet<int> allocatedGroups = new();
        readonly Stack<int> freeGroups = new();
        int nextGroup = ParticlePhase.GroupMask;

        readonly GraphicsBuffer positions;      // float4: position, inverse mass
        readonly GraphicsBuffer prevPositions;  // float4: position at the start of the substep
        readonly GraphicsBuffer predicted;      // float4: predicted position, for the precise velocity update
                                                // (see UpdateVelocities in Particles.compute)
        readonly GraphicsBuffer stepStart;      // float4: position at the start of the step (friction anchors)
        readonly GraphicsBuffer velocities;     // float4: velocity, unused
        readonly GraphicsBuffer phases;         // int
        readonly GraphicsBuffer deltas;         // int4 per particle: fixed-point delta, contribution count
        readonly GraphicsBuffer contactCounts;  // uint per particle: active contacts, see Contacts.compute
        readonly GraphicsBuffer displacements;  // float4 per particle: corrections of the distance colour sweep
        readonly GraphicsBuffer activeSlots;    // uint, the first activeCount entries are valid
        readonly GraphicsBuffer restPositions;  // float4: rest position, w 1 if set (self-collision filter)
        readonly GraphicsBuffer externalDeltaV; // float4: velocity change from aerodynamics, per substep
        readonly Vector4[] restPositionsCpu;
        bool restPositionsDirty;
        readonly bool[] kinematic;              // inverse mass 0, as last written; drives the constraint colouring

        GraphicsBuffer writeSlots;
        GraphicsBuffer writeStates;
        int[] writeSlotsCpu = Array.Empty<int>();
        ParticleState[] writeStatesCpu = Array.Empty<ParticleState>();

        readonly int[] activeSlotsCpu;
        int activeCount;
        uint substepCounter;   // wraps after 2^32 substeps; break groups only compare differences
        int syncedAllocatorVersion = -1;

        SolverStats stats;
        bool disposed;

        public SolverCore(SolverSettings settings)
        {
            this.settings = settings ?? throw new ArgumentNullException(nameof(settings));
            settings.Validate();

            particleKernels = SolverShaders.LoadCompute(SolverShaders.ParticlesPath);
            distanceKernels = SolverShaders.LoadCompute(SolverShaders.DistanceConstraintsPath);
            writeKernel = particleKernels.FindKernel("WriteParticles");
            predictKernel = particleKernels.FindKernel("Predict");
            applyDeltasKernel = particleKernels.FindKernel("ApplyDeltas");
            applyDisplacementsKernel = particleKernels.FindKernel("ApplyDisplacements");
            collideGroundKernel = particleKernels.FindKernel("CollideGround");
            updateVelocitiesKernel = particleKernels.FindKernel("UpdateVelocities");
            solveColoredKernel = distanceKernels.FindKernel("SolveColored");
            countDistanceKernel = distanceKernels.FindKernel("Count");
            solveDistanceKernel = distanceKernels.FindKernel("Solve");
            contactKernels = SolverShaders.LoadCompute(SolverShaders.ContactsPath);
            countContactsKernel = contactKernels.FindKernel("CountContacts");
            solveContactsKernel = contactKernels.FindKernel("SolveContacts");
            colliderKernels = SolverShaders.LoadCompute(SolverShaders.CollidersPath);
            collideShapesKernel = colliderKernels.FindKernel("CollideShapes");
            countShapeContactsKernel = colliderKernels.FindKernel("CountShapeContacts");
            triangleKernels = SolverShaders.LoadCompute(SolverShaders.TriangleMeshesPath);
            aerodynamicsKernel = triangleKernels.FindKernel("Aerodynamics");
            normalsKernel = triangleKernels.FindKernel("Normals");
            volumeGradientsKernel = triangleKernels.FindKernel("VolumeGradients");
            volumeSolveKernel = triangleKernels.FindKernel("VolumeSolve");
            volumeApplyKernel = triangleKernels.FindKernel("VolumeApply");
            shapeMatchingKernels = SolverShaders.LoadCompute(SolverShaders.ShapeMatchingPath);
            shapeMatchKernel = shapeMatchingKernels.FindKernel("ShapeMatch");

            int capacity = settings.maxParticles;
            allocator = new ParticleAllocator(capacity);
            distanceConstraints = new DistanceConstraintSet(capacity);
            distanceConstraints.Broken += ids => DistanceConstraintsBroken?.Invoke(ids);
            triangleMeshes = new TriangleMeshSet(capacity);
            shapeMatching = new ShapeMatchingSet(capacity, shapeMatchingKernels,
                shapeMatchingKernels.FindKernel("CopyStates"));
            activeSlotsCpu = new int[capacity];
            restPositionsCpu = new Vector4[capacity];
            kinematic = new bool[capacity];

            positions = CreateBuffer(capacity, 16, "Positions");
            prevPositions = CreateBuffer(capacity, 16, "PrevPositions");
            predicted = CreateBuffer(capacity, 16, "PredictedPositions");
            stepStart = CreateBuffer(capacity, 16, "StepStartPositions");
            velocities = CreateBuffer(capacity, 16, "Velocities");
            phases = CreateBuffer(capacity, sizeof(int), "Phases");
            deltas = CreateBuffer(capacity * 4, sizeof(int), "Deltas");
            contactCounts = CreateBuffer(capacity, sizeof(uint), "ContactCounts");
            displacements = CreateBuffer(capacity, 16, "Displacements");
            activeSlots = CreateBuffer(capacity, sizeof(uint), "ActiveSlots");
            restPositions = CreateBuffer(capacity, 16, "RestPositions");
            externalDeltaV = CreateBuffer(capacity, 16, "ExternalDeltaV");
            grid = new NeighborGrid(capacity);

            // GPU memory starts undefined. Clear what kernels may read before a particle is written.
            var zeros4 = new Vector4[capacity];
            positions.SetData(zeros4);
            prevPositions.SetData(zeros4);
            predicted.SetData(zeros4);
            stepStart.SetData(zeros4);
            velocities.SetData(zeros4);
            restPositions.SetData(zeros4);
            externalDeltaV.SetData(zeros4);
            phases.SetData(new int[capacity]);
            deltas.SetData(new int[capacity * 4]);
            displacements.SetData(new Vector4[capacity]);

            clock = new FixedStepClock(settings.timeStep, settings.maxStepsPerFrame);
            commands = new CommandBuffer { name = "UnifiedSolver" };

            if (SystemInfo.supportsGpuRecorder)
            {
                gpuRecorder = SolverProfiling.Step.GetRecorder();
                gpuRecorder.enabled = true;
            }

            stats.GpuMilliseconds = float.NaN;
        }

        /// <summary>Settings read at the start of every step. Changes take effect on the next step.</summary>
        public SolverSettings Settings => settings;

        public SolverStats Stats => stats;

        /// <summary>Fraction of a step not yet simulated, in [0, 1). Useful for render interpolation.</summary>
        public float InterpolationAlpha => clock.Alpha;

        public bool IsDisposed => disposed;

        public int ParticleCapacity => allocator.Capacity;

        /// <summary>Number of allocated particles.</summary>
        public int ParticleCount => allocator.Count;

        public int DistanceConstraintCount => distanceConstraints.Count;

        public int ColliderCount => colliders.Count;

        public int TriangleMeshCount => triangleMeshes.Count;

        /// <summary>Number of shape-matched bodies.</summary>
        public int BodyCount => shapeMatching.Count;

        /// <summary>
        /// Raised when broken distance constraints have been removed, with their ids. Breaks happen on the GPU and
        /// are read back asynchronously, so this arrives one or a few frames after the break (or immediately after
        /// <see cref="ProcessBrokenConstraints"/>). The ids may be reused by the next add.
        /// </summary>
        public event Action<IReadOnlyList<int>> DistanceConstraintsBroken;

        // Read by the particle renderer. They describe the state after the last Simulate or Step call.
        internal GraphicsBuffer PositionBuffer => positions;
        internal GraphicsBuffer PhaseBuffer => phases;
        internal GraphicsBuffer ActiveSlotBuffer => activeSlots;

        /// <summary>
        /// Unit normal per particle of a triangle mesh, updated after the steps of each frame and after uploads.
        /// </summary>
        internal GraphicsBuffer NormalBuffer => triangleMeshes.Normals;

        /// <summary>Body states (pose, render transform) by body id, see Bodies.hlsl. Replaced when it grows.</summary>
        internal GraphicsBuffer BodyStateBuffer => shapeMatching.States;
        internal int ActiveCount => activeCount;

        /// <summary>
        /// Advances the clock by <paramref name="deltaTime"/> and runs all steps that are due, up to
        /// <see cref="SolverSettings.maxStepsPerFrame"/>. Pending particle and constraint changes are uploaded
        /// even when no step is due. Returns the number of steps executed.
        /// </summary>
        public int Simulate(float deltaTime)
        {
            ThrowIfDisposed();
            using (SolverProfiling.Simulate.Auto())
            {
                settings.Validate();
                clock.StepSize = settings.timeStep;
                clock.MaxStepsPerFrame = settings.maxStepsPerFrame;

                int steps = clock.Advance(deltaTime);
                Execute(steps);
                return steps;
            }
        }

        /// <summary>Runs exactly one step, independent of the clock. Used for single-stepping and tests.</summary>
        public void Step()
        {
            ThrowIfDisposed();
            using (SolverProfiling.Simulate.Auto())
            {
                settings.Validate();
                Execute(1);
            }
        }

        /// <summary>
        /// Allocates <c>slots.Length</c> particles and writes their slots, or allocates none and returns false if
        /// the pool is too small. New particles must be initialised with <see cref="WriteParticles"/>.
        /// </summary>
        public bool TryAllocateParticles(Span<int> slots)
        {
            ThrowIfDisposed();
            return allocator.TryAllocate(slots);
        }

        /// <summary>
        /// Returns particles to the pool. Constraints that still refer to them must be removed by the caller.
        /// </summary>
        public void FreeParticles(ReadOnlySpan<int> slots)
        {
            ThrowIfDisposed();
            allocator.Free(slots);
            foreach (int slot in slots)
            {
                kinematic[slot] = false;
                if (restPositionsCpu[slot].w != 0f)
                {
                    restPositionsCpu[slot] = Vector4.zero;
                    restPositionsDirty = true;
                }
            }
        }

        /// <summary>
        /// Sets the rest positions of allocated particles, for example the vertices of a cloth mesh. Particles of the
        /// same group that are closer than about the contact distance 2r at rest never collide with each other, so
        /// self-collision does not fight the constraints between mesh neighbours (Flex §8). Freed particles lose
        /// their rest position. Uploaded with the next step.
        /// </summary>
        public void SetRestPositions(ReadOnlySpan<int> slots, ReadOnlySpan<Vector3> rest)
        {
            ThrowIfDisposed();
            if (slots.Length != rest.Length)
                throw new ArgumentException("slots and rest positions must have the same length");
            for (int i = 0; i < slots.Length; i++)
            {
                if (!allocator.IsAllocated(slots[i]))
                    throw new ArgumentException($"slot {slots[i]} is not allocated", nameof(slots));
                if (!IsFinite(rest[i]))
                    throw new ArgumentException($"rest position {i} is not finite", nameof(rest));
            }
            for (int i = 0; i < slots.Length; i++)
                restPositionsCpu[slots[i]] = new Vector4(rest[i].x, rest[i].y, rest[i].z, 1f);
            restPositionsDirty |= slots.Length > 0;
        }

        /// <summary>
        /// Registers a triangle mesh over particles (three slots per triangle): aerodynamic drag and lift and an
        /// optional volume constraint (see <see cref="TriangleMeshProperties"/>), and vertex normals for rendering.
        /// Returns the mesh id. Remove the mesh before freeing its particles.
        /// </summary>
        public int AddTriangleMesh(ReadOnlySpan<int> triangles, TriangleMeshProperties properties)
        {
            ThrowIfDisposed();
            return triangleMeshes.Add(triangles, properties);
        }

        public void SetTriangleMeshProperties(int mesh, TriangleMeshProperties properties)
        {
            ThrowIfDisposed();
            triangleMeshes.SetProperties(mesh, properties);
        }

        public TriangleMeshProperties GetTriangleMeshProperties(int mesh)
        {
            ThrowIfDisposed();
            return triangleMeshes.GetProperties(mesh);
        }

        public void RemoveTriangleMesh(int mesh)
        {
            ThrowIfDisposed();
            triangleMeshes.Remove(mesh);
        }

        /// <summary>
        /// Reserves a particle group no other caller of this method gets, for an actor whose particles must not
        /// collide with each other but with everything else, such as a body. Groups are handed out from
        /// <see cref="ParticlePhase.GroupMask"/> downwards, so they stay clear of small groups chosen by hand.
        /// </summary>
        public int AllocateGroup()
        {
            ThrowIfDisposed();
            int group;
            if (freeGroups.Count > 0)
                group = freeGroups.Pop();
            else if (nextGroup > 0)
                group = nextGroup--;
            else
                throw new InvalidOperationException("all particle groups are in use");
            allocatedGroups.Add(group);
            return group;
        }

        public void FreeGroup(int group)
        {
            ThrowIfDisposed();
            if (!allocatedGroups.Remove(group))
                throw new ArgumentException($"group {group} was not allocated", nameof(group));
            freeGroups.Push(group);
        }

        /// <summary>
        /// Makes particles one rigid, soft or plastic body through a shape matching constraint (Flex §5). Returns
        /// the body id. The particles must already be written at <c>position + rotation · restPosition</c> with
        /// inverse masses 1 / <paramref name="masses"/>, and should share a group of their own without
        /// self-collision (see <see cref="AllocateGroup"/>). <paramref name="sdf"/> holds, per particle, the gradient
        /// and value of the body's signed distance in rest space (see <see cref="BodyShape.Sdf"/>); with it, the
        /// contacts push overlapping bodies apart in the right direction even when they interpenetrate deeply
        /// (Flex §5.1). Pass an empty span to collide as plain spheres. Remove the body before freeing its particles.
        /// </summary>
        public int AddShapeMatching(ReadOnlySpan<int> slots, ReadOnlySpan<Vector3> restPositions,
            ReadOnlySpan<float> masses, ReadOnlySpan<Vector4> sdf, ShapeMatchingProperties properties,
            Vector3 position, Quaternion rotation)
        {
            ThrowIfDisposed();
            foreach (int slot in slots)
            {
                if (!allocator.IsAllocated(slot))
                    throw new ArgumentException($"slot {slot} is not allocated", nameof(slots));
            }
            return shapeMatching.Add(slots, restPositions, masses, sdf, properties, position, rotation,
                settings.particleRadius);
        }

        public void RemoveShapeMatching(int body)
        {
            ThrowIfDisposed();
            shapeMatching.Remove(body);
        }

        public bool ContainsShapeMatching(int body)
        {
            ThrowIfDisposed();
            return shapeMatching.Contains(body);
        }

        public ShapeMatchingProperties GetShapeMatchingProperties(int body)
        {
            ThrowIfDisposed();
            return shapeMatching.GetProperties(body);
        }

        /// <summary>Changes stiffness and plasticity of a body; uploaded with the next step.</summary>
        public void SetShapeMatchingProperties(int body, ShapeMatchingProperties properties)
        {
            ThrowIfDisposed();
            shapeMatching.SetProperties(body, properties);
        }

        /// <summary>
        /// Reads the pose of a body after the last step back from the GPU. Synchronous and slow: for tests and
        /// tools. The body renderer reads the poses on the GPU instead.
        /// </summary>
        public BodyState ReadBodyState(int body)
        {
            ThrowIfDisposed();
            return shapeMatching.ReadState(body);
        }

        /// <summary>Reads the poses of several bodies with one transfer; see <see cref="ReadBodyState"/>.</summary>
        public void ReadBodyStates(ReadOnlySpan<int> bodies, Span<BodyState> destination)
        {
            ThrowIfDisposed();
            shapeMatching.ReadStates(bodies, destination);
        }

        /// <summary>
        /// Overwrites the full state of allocated particles. The upload happens immediately. List each slot at most
        /// once per call; for duplicates it is undefined which state wins.
        /// </summary>
        public void WriteParticles(ReadOnlySpan<int> slots, ReadOnlySpan<ParticleState> states)
        {
            ThrowIfDisposed();
            if (slots.Length != states.Length)
                throw new ArgumentException("slots and states must have the same length");

            for (int i = 0; i < slots.Length; i++)
            {
                if (!allocator.IsAllocated(slots[i]))
                    throw new ArgumentException($"slot {slots[i]} is not allocated", nameof(slots));
                ParticleState s = states[i];
                if (!IsFinite(s.position) || !IsFinite(s.velocity) || !(s.inverseMass >= 0f) ||
                    float.IsInfinity(s.inverseMass))
                    throw new ArgumentException($"particle state {i} is not finite or has negative inverse mass",
                        nameof(states));
            }

            int n = slots.Length;
            if (n == 0)
                return;

            for (int i = 0; i < n; i++)
            {
                bool isKinematic = states[i].inverseMass == 0f;
                if (kinematic[slots[i]] != isKinematic)
                {
                    kinematic[slots[i]] = isKinematic;
                    distanceConstraints.MarkColoringDirty();
                }
            }

            EnsureWriteCapacity(n);
            slots.CopyTo(writeSlotsCpu);
            states.CopyTo(writeStatesCpu);

            commands.Clear();
            commands.SetBufferData(writeSlots, writeSlotsCpu, 0, 0, n);
            commands.SetBufferData(writeStates, writeStatesCpu, 0, 0, n);
            commands.SetComputeBufferParam(particleKernels, writeKernel, ShaderIds.WriteSlots, writeSlots);
            commands.SetComputeBufferParam(particleKernels, writeKernel, ShaderIds.WriteStates, writeStates);
            BindParticleBuffers(commands, writeKernel);
            commands.SetComputeIntParam(particleKernels, ShaderIds.WriteCount, n);
            commands.DispatchCompute(particleKernels, writeKernel, SolverShaders.GroupCount(n), 1, 1);
            Graphics.ExecuteCommandBuffer(commands);
        }

        /// <summary>Reads one particle back from the GPU. Synchronous and slow: for tests and debugging.</summary>
        public ParticleState ReadParticle(int slot)
        {
            ThrowIfDisposed();
            if ((uint)slot >= (uint)ParticleCapacity)
                throw new ArgumentOutOfRangeException(nameof(slot));

            var x = new Vector4[1];
            var v = new Vector4[1];
            var phase = new int[1];
            positions.GetData(x, 0, slot, 1);
            velocities.GetData(v, 0, slot, 1);
            phases.GetData(phase, 0, slot, 1);
            return new ParticleState
            {
                position = x[0],
                inverseMass = x[0].w,
                velocity = v[0],
                phase = phase[0],
            };
        }

        /// <summary>
        /// Reads all <see cref="ParticleCapacity"/> slots back from the GPU. Synchronous and slow: for tests and
        /// debugging. Slots that are not allocated hold stale data.
        /// </summary>
        public void ReadParticles(ParticleState[] destination)
        {
            ThrowIfDisposed();
            if (destination == null)
                throw new ArgumentNullException(nameof(destination));
            if (destination.Length < ParticleCapacity)
                throw new ArgumentException("destination is smaller than the particle capacity", nameof(destination));

            var x = new Vector4[ParticleCapacity];
            var v = new Vector4[ParticleCapacity];
            var phase = new int[ParticleCapacity];
            positions.GetData(x);
            velocities.GetData(v);
            phases.GetData(phase);
            for (int i = 0; i < ParticleCapacity; i++)
            {
                destination[i] = new ParticleState
                {
                    position = x[i],
                    inverseMass = x[i].w,
                    velocity = v[i],
                    phase = phase[i],
                };
            }
        }

        /// <summary>Adds distance constraints and writes their ids. Uploaded with the next step.</summary>
        public void AddDistanceConstraints(ReadOnlySpan<DistanceConstraint> constraints, Span<int> ids)
        {
            ThrowIfDisposed();
            distanceConstraints.Add(constraints, ids);
        }

        public int AddDistanceConstraint(DistanceConstraint constraint)
        {
            Span<DistanceConstraint> source = stackalloc DistanceConstraint[1];
            Span<int> id = stackalloc int[1];
            source[0] = constraint;
            AddDistanceConstraints(source, id);
            return id[0];
        }

        /// <summary>
        /// Replaces the kinematic collision shapes. Poses are those at the end of the next simulated frame; the solver
        /// moves each shape there from its pose at the end of the previous frame (matched by
        /// <see cref="SolverColliderShape.id"/>), so the shape's motion drives friction. Call it every frame for moving
        /// shapes; the <see cref="Solver"/> component does this for all <see cref="SolverCollider"/> components.
        /// </summary>
        public void SetColliders(ReadOnlySpan<SolverColliderShape> shapes)
        {
            ThrowIfDisposed();
            colliders.Set(shapes);
        }

        /// <summary>False once a constraint was removed, also by breaking (after the break was read back).</summary>
        public bool ContainsDistanceConstraint(int id)
        {
            ThrowIfDisposed();
            return distanceConstraints.Contains(id);
        }

        /// <summary>
        /// Waits for the read back of all broken constraints so far, removes them and raises
        /// <see cref="DistanceConstraintsBroken"/>. Simulate does this without waiting; tests call it to be exact.
        /// </summary>
        public void ProcessBrokenConstraints()
        {
            ThrowIfDisposed();
            distanceConstraints.ProcessBrokenReadbacks(wait: true);
        }

        public void RemoveDistanceConstraints(ReadOnlySpan<int> ids)
        {
            ThrowIfDisposed();
            distanceConstraints.Remove(ids);
        }

        public DistanceConstraint GetDistanceConstraint(int id)
        {
            ThrowIfDisposed();
            return distanceConstraints.Get(id);
        }

        public void Dispose()
        {
            if (disposed)
                return;
            disposed = true;

            commands.Release();
            positions.Release();
            prevPositions.Release();
            predicted.Release();
            stepStart.Release();
            velocities.Release();
            phases.Release();
            deltas.Release();
            contactCounts.Release();
            displacements.Release();
            activeSlots.Release();
            writeSlots?.Release();
            writeStates?.Release();
            restPositions.Release();
            externalDeltaV.Release();
            distanceConstraints.Dispose();
            triangleMeshes.Dispose();
            shapeMatching.Dispose();
            grid.Dispose();
            colliders.Dispose();
        }

        void Execute(int steps)
        {
            stopwatch.Restart();
            distanceConstraints.ProcessBrokenReadbacks(wait: false);
            commands.Clear();

            bool recorded = RecordUploads(commands);
            bool readBroken = steps > 0 && distanceConstraints.HasBreakable;
            if (steps > 0)
            {
                colliders.RecordUpload(commands);
                if (readBroken)
                    distanceConstraints.RecordClearBrokenList(commands);
                BindStepBuffers(commands);
                for (int i = 0; i < steps; i++)
                    RecordStep(commands, i, steps);
                RecordNormals(commands);
                recorded = true;
            }
            else if (recorded)
            {
                // New particles or meshes get their normals even while paused.
                BindTriangleBuffers(commands, normalsKernel);
                RecordNormals(commands);
            }

            if (recorded)
                Graphics.ExecuteCommandBuffer(commands);
            shapeMatching.ReleaseRetiredBuffers();
            if (readBroken)
                distanceConstraints.RequestBrokenReadback();
            stopwatch.Stop();

            stats.StepsLastFrame = steps;
            stats.TotalSteps += steps;
            stats.SimulatedTime += steps * (double)settings.timeStep;
            stats.DroppedSteps = clock.DroppedSteps;
            if (recorded)
                stats.CpuMilliseconds = (float)stopwatch.Elapsed.TotalMilliseconds;
            stats.GpuMilliseconds = gpuRecorder is { isValid: true }
                ? gpuRecorder.gpuElapsedNanoseconds * 1e-6f
                : float.NaN;
        }

        bool RecordUploads(CommandBuffer cmd)
        {
            bool recorded = distanceConstraints.RecordUpload(cmd, kinematic);
            recorded |= triangleMeshes.RecordUpload(cmd);
            recorded |= shapeMatching.RecordUpload(cmd);

            if (restPositionsDirty)
            {
                restPositionsDirty = false;
                cmd.SetBufferData(restPositions, restPositionsCpu);
                recorded = true;
            }

            if (syncedAllocatorVersion != allocator.Version)
            {
                syncedAllocatorVersion = allocator.Version;
                activeCount = allocator.CopyAllocatedSlots(activeSlotsCpu);
                if (activeCount > 0)
                {
                    cmd.SetBufferData(activeSlots, activeSlotsCpu, 0, 0, activeCount);
                    recorded = true;
                }
            }

            return recorded;
        }

        void BindStepBuffers(CommandBuffer cmd)
        {
            BindParticleBuffers(cmd, predictKernel);
            BindParticleBuffers(cmd, applyDeltasKernel);
            BindParticleBuffers(cmd, applyDisplacementsKernel);
            BindParticleBuffers(cmd, collideGroundKernel);
            BindBodyContactBuffers(cmd, particleKernels, collideGroundKernel);
            BindParticleBuffers(cmd, updateVelocitiesKernel);
            BindContactBuffers(cmd);
            BindColliderBuffers(cmd);

            if (distanceConstraints.ConstraintBuffer != null)
            {
                foreach (int k in new[] { solveColoredKernel, countDistanceKernel, solveDistanceKernel })
                {
                    cmd.SetComputeBufferParam(distanceKernels, k, ShaderIds.ConstraintOrder,
                        distanceConstraints.OrderBuffer);
                    cmd.SetComputeBufferParam(distanceKernels, k, ShaderIds.Displacements, displacements);
                    cmd.SetComputeBufferParam(distanceKernels, k, ShaderIds.Positions, positions);
                    cmd.SetComputeBufferParam(distanceKernels, k, ShaderIds.PrevPositions, prevPositions);
                    cmd.SetComputeBufferParam(distanceKernels, k, ShaderIds.Deltas, deltas);
                    cmd.SetComputeBufferParam(distanceKernels, k, ShaderIds.DistanceConstraints,
                        distanceConstraints.ConstraintBuffer);
                    cmd.SetComputeBufferParam(distanceKernels, k, ShaderIds.DistanceLambdas,
                        distanceConstraints.LambdaBuffer);
                    cmd.SetComputeBufferParam(distanceKernels, k, ShaderIds.DistanceBroken,
                        distanceConstraints.BrokenStateBuffer);
                    cmd.SetComputeBufferParam(distanceKernels, k, ShaderIds.BrokenList,
                        distanceConstraints.BrokenList);
                    cmd.SetComputeBufferParam(distanceKernels, k, ShaderIds.BreakGroups,
                        distanceConstraints.BreakGroups);
                }
                cmd.SetComputeIntParam(distanceKernels, ShaderIds.BrokenListCapacity,
                    DistanceConstraintSet.BrokenListCapacity);
            }

            BindTriangleBuffers(cmd, aerodynamicsKernel);
            BindTriangleBuffers(cmd, normalsKernel);
            BindTriangleBuffers(cmd, volumeGradientsKernel);
            BindTriangleBuffers(cmd, volumeSolveKernel);
            BindTriangleBuffers(cmd, volumeApplyKernel);

            ComputeShader m = shapeMatchingKernels;
            cmd.SetComputeBufferParam(m, shapeMatchKernel, ShaderIds.Positions, positions);
            cmd.SetComputeBufferParam(m, shapeMatchKernel, ShaderIds.Bodies, shapeMatching.Bodies);
            cmd.SetComputeBufferParam(m, shapeMatchKernel, ShaderIds.BodyParticles, shapeMatching.BodyParticles);
            cmd.SetComputeBufferParam(m, shapeMatchKernel, ShaderIds.BodyRestOffsets, shapeMatching.RestOffsets);
            cmd.SetComputeBufferParam(m, shapeMatchKernel, ShaderIds.BodyDeviations, shapeMatching.Deviations);
            cmd.SetComputeBufferParam(m, shapeMatchKernel, ShaderIds.BodyStates, shapeMatching.States);
            cmd.SetComputeBufferParam(m, shapeMatchKernel, ShaderIds.BodyContacts, shapeMatching.BodyContacts);
        }

        void BindTriangleBuffers(CommandBuffer cmd, int kernel)
        {
            ComputeShader s = triangleKernels;
            cmd.SetComputeBufferParam(s, kernel, ShaderIds.Positions, positions);
            cmd.SetComputeBufferParam(s, kernel, ShaderIds.Velocities, velocities);
            cmd.SetComputeBufferParam(s, kernel, ShaderIds.ExternalDeltaV, externalDeltaV);
            cmd.SetComputeBufferParam(s, kernel, ShaderIds.Normals, triangleMeshes.Normals);
            cmd.SetComputeBufferParam(s, kernel, ShaderIds.ActiveSlots, activeSlots);
            cmd.SetComputeBufferParam(s, kernel, ShaderIds.Triangles, triangleMeshes.Triangles);
            cmd.SetComputeBufferParam(s, kernel, ShaderIds.Meshes, triangleMeshes.MeshBuffer);
            cmd.SetComputeBufferParam(s, kernel, ShaderIds.ParticleTriangles, triangleMeshes.ParticleTriangles);
            cmd.SetComputeBufferParam(s, kernel, ShaderIds.TriangleRefs, triangleMeshes.TriangleRefs);
            cmd.SetComputeBufferParam(s, kernel, ShaderIds.MeshParticles, triangleMeshes.MeshParticles);
            cmd.SetComputeBufferParam(s, kernel, ShaderIds.VolumeGradients, triangleMeshes.VolumeGradients);
            cmd.SetComputeBufferParam(s, kernel, ShaderIds.VolumeStates, triangleMeshes.VolumeStates);
        }

        // Vertex normals of all triangle meshes for rendering, once per frame after the steps.
        void RecordNormals(CommandBuffer cmd)
        {
            if (triangleMeshes.TriangleCount == 0 || activeCount == 0)
                return;
            cmd.SetComputeIntParam(triangleKernels, ShaderIds.ActiveCount, activeCount);
            cmd.DispatchCompute(triangleKernels, normalsKernel, SolverShaders.GroupCount(activeCount), 1, 1);
        }

        // The volume constraint of every closed mesh with pressure: gradient per particle, one global reduction for
        // the multiplier, then the correction (PBD §4.4 with XPBD compliance). Applied directly, like a Gauss-Seidel
        // step over the group, because each particle receives exactly one correction.
        void RecordVolumeConstraints(CommandBuffer cmd, int iteration)
        {
            cmd.SetComputeIntParam(triangleKernels, ShaderIds.FirstIteration, iteration == 0 ? 1 : 0);
            foreach (TriangleMeshSet.VolumeMesh mesh in triangleMeshes.VolumeMeshes)
            {
                if (mesh.particleCount == 0)
                    continue;
                int groups = SolverShaders.GroupCount(mesh.particleCount);
                cmd.SetComputeIntParam(triangleKernels, ShaderIds.MeshIndex, mesh.index);
                cmd.DispatchCompute(triangleKernels, volumeGradientsKernel, groups, 1, 1);
                cmd.DispatchCompute(triangleKernels, volumeSolveKernel, 1, 1, 1);
                cmd.DispatchCompute(triangleKernels, volumeApplyKernel, groups, 1, 1);
            }
        }

        void BindContactBuffers(CommandBuffer cmd)
        {
            for (int pass = 0; pass < 2; pass++)
            {
                int k = pass == 0 ? countContactsKernel : solveContactsKernel;
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.Positions, positions);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.PrevPositions, prevPositions);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.ActiveSlots, activeSlots);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.Neighbors, grid.Neighbors);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.NeighborCounts, grid.NeighborCounts);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.ParticleSdf, shapeMatching.ParticleSdf);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.ParticleBodies, shapeMatching.ParticleBodies);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.BodyStates, shapeMatching.States);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.ContactCounts, contactCounts);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.BodyContacts, shapeMatching.BodyContacts);
            }
            cmd.SetComputeBufferParam(contactKernels, solveContactsKernel, ShaderIds.StepStart, stepStart);
            cmd.SetComputeBufferParam(contactKernels, solveContactsKernel, ShaderIds.Deltas, deltas);
        }

        void BindColliderBuffers(CommandBuffer cmd)
        {
            foreach (int k in new[] { countShapeContactsKernel, collideShapesKernel })
            {
                cmd.SetComputeBufferParam(colliderKernels, k, ShaderIds.Positions, positions);
                cmd.SetComputeBufferParam(colliderKernels, k, ShaderIds.PrevPositions, prevPositions);
                cmd.SetComputeBufferParam(colliderKernels, k, ShaderIds.ActiveSlots, activeSlots);
                cmd.SetComputeBufferParam(colliderKernels, k, ShaderIds.Colliders, colliders.ColliderBuffer);
                cmd.SetComputeBufferParam(colliderKernels, k, ShaderIds.SdfInfos, colliders.SdfInfoBuffer);
                cmd.SetComputeBufferParam(colliderKernels, k, ShaderIds.SdfValues, colliders.SdfValueBuffer);
                BindBodyContactBuffers(cmd, colliderKernels, k);
            }
        }

        // Body data that contacts of body particles need (BodyContacts.hlsl).
        void BindBodyContactBuffers(CommandBuffer cmd, ComputeShader shader, int kernel)
        {
            cmd.SetComputeBufferParam(shader, kernel, ShaderIds.ParticleBodies, shapeMatching.ParticleBodies);
            cmd.SetComputeBufferParam(shader, kernel, ShaderIds.BodyStates, shapeMatching.States);
            cmd.SetComputeBufferParam(shader, kernel, ShaderIds.BodyContacts, shapeMatching.BodyContacts);
        }

        void BindParticleBuffers(CommandBuffer cmd, int kernel)
        {
            cmd.SetComputeBufferParam(particleKernels, kernel, ShaderIds.Positions, positions);
            cmd.SetComputeBufferParam(particleKernels, kernel, ShaderIds.PrevPositions, prevPositions);
            cmd.SetComputeBufferParam(particleKernels, kernel, ShaderIds.Predicted, predicted);
            cmd.SetComputeBufferParam(particleKernels, kernel, ShaderIds.StepStart, stepStart);
            cmd.SetComputeBufferParam(particleKernels, kernel, ShaderIds.Velocities, velocities);
            cmd.SetComputeBufferParam(particleKernels, kernel, ShaderIds.Phases, phases);
            cmd.SetComputeBufferParam(particleKernels, kernel, ShaderIds.Deltas, deltas);
            cmd.SetComputeBufferParam(particleKernels, kernel, ShaderIds.Displacements, displacements);
            cmd.SetComputeBufferParam(particleKernels, kernel, ShaderIds.ActiveSlots, activeSlots);
            cmd.SetComputeBufferParam(particleKernels, kernel, ShaderIds.ExternalDeltaV, externalDeltaV);
        }

        // One step follows Flex Alg. 1 combined with Small Steps Alg. 1:
        //   collision detection once (neighbour lists and contacts with a margin, reused by all substeps),
        //   then per substep: predict → iterations × constraint groups (distance constraints: Gauss-Seidel over graph
        //   colours; volumes; contacts: Jacobi, averaged, SOR; colliders; ground; shape matching) → update velocities.
        // stepIndex of stepCount: the position of this step in the frame, for the motion of kinematic shapes.
        void RecordStep(CommandBuffer cmd, int stepIndex, int stepCount)
        {
            cmd.BeginSample(SolverProfiling.Step);

            // Neighbour lists are built once per step from the positions at its start. The search radius adds a
            // margin to the contact distance 2r, so pairs that approach each other during the step are already
            // listed (Flex §9, Small Steps §4.2). Contacts themselves are evaluated in every substep.
            cmd.BeginSample(SolverProfiling.CollisionDetection);
            grid.RecordBuild(cmd, positions, phases, restPositions, activeSlots, activeCount,
                settings.ContactSearchRadius, RestFilterFactor * 2f * settings.particleRadius);
            cmd.EndSample(SolverProfiling.CollisionDetection);

            if (activeCount > 0)
            {
                float h = settings.SubstepDeltaTime;
                int particleGroups = SolverShaders.GroupCount(activeCount);
                bool distance = distanceConstraints.Count > 0;

                cmd.SetComputeIntParam(particleKernels, ShaderIds.ActiveCount, activeCount);
                cmd.SetComputeFloatParam(particleKernels, ShaderIds.SubstepDt, h);
                cmd.SetComputeVectorParam(particleKernels, ShaderIds.Gravity, settings.gravity);
                cmd.SetComputeFloatParam(particleKernels, ShaderIds.VelocityDecay, Mathf.Exp(-settings.damping * h));
                cmd.SetComputeFloatParam(particleKernels, ShaderIds.Relaxation, settings.relaxation);
                cmd.SetComputeFloatParam(particleKernels, ShaderIds.ParticleRadius, settings.particleRadius);
                cmd.SetComputeVectorParam(particleKernels, ShaderIds.GroundPlane, new Vector4(0f, 1f, 0f, 0f));
                cmd.SetComputeFloatParam(particleKernels, ShaderIds.MaxDepenetrationSpeed,
                    settings.maxDepenetrationSpeed);
                cmd.SetComputeFloatParam(particleKernels, ShaderIds.StaticFriction, settings.staticFriction);
                cmd.SetComputeFloatParam(particleKernels, ShaderIds.DynamicFriction, settings.dynamicFriction);
                cmd.SetComputeIntParam(contactKernels, ShaderIds.ActiveCount, activeCount);
                cmd.SetComputeFloatParam(contactKernels, ShaderIds.ParticleRadius, settings.particleRadius);
                cmd.SetComputeFloatParam(contactKernels, ShaderIds.SubstepDt, h);
                cmd.SetComputeFloatParam(contactKernels, ShaderIds.MaxDepenetrationSpeed,
                    settings.maxDepenetrationSpeed);
                cmd.SetComputeFloatParam(contactKernels, ShaderIds.StaticFriction, settings.staticFriction);
                cmd.SetComputeFloatParam(contactKernels, ShaderIds.DynamicFriction, settings.dynamicFriction);
                Vector3 up = settings.gravity.sqrMagnitude > 0f ? -settings.gravity.normalized : Vector3.zero;
                cmd.SetComputeVectorParam(contactKernels, ShaderIds.StackUp, up);
                cmd.SetComputeFloatParam(contactKernels, ShaderIds.StackMassScale, settings.stackMassScale);
                cmd.SetComputeIntParam(contactKernels, ShaderIds.CountedContacts, shapeMatching.Count > 0 ? 1 : 0);
                cmd.SetComputeVectorParam(contactKernels, ShaderIds.GroundPlane, new Vector4(0f, 1f, 0f, 0f));
                cmd.SetComputeIntParam(contactKernels, ShaderIds.GroundEnabled, settings.groundPlane ? 1 : 0);
                cmd.SetComputeFloatParam(distanceKernels, ShaderIds.SubstepDt, h);
                cmd.SetComputeFloatParam(distanceKernels, ShaderIds.ForceSmoothing, 1f / settings.substeps);
                cmd.SetComputeIntParam(distanceKernels, ShaderIds.BreakCooldown, settings.substeps);
                cmd.SetComputeIntParam(colliderKernels, ShaderIds.ActiveCount, activeCount);
                cmd.SetComputeIntParam(colliderKernels, ShaderIds.ColliderCount, colliders.Count);
                cmd.SetComputeFloatParam(colliderKernels, ShaderIds.ParticleRadius, settings.particleRadius);
                cmd.SetComputeFloatParam(colliderKernels, ShaderIds.SubstepDt, h);
                cmd.SetComputeFloatParam(colliderKernels, ShaderIds.MaxDepenetrationSpeed,
                    settings.maxDepenetrationSpeed);
                float substepsInFrame = stepCount * settings.substeps;
                bool aerodynamics = triangleMeshes.HasAerodynamics;
                bool volumes = triangleMeshes.VolumeMeshes.Count > 0;
                cmd.SetComputeIntParam(particleKernels, ShaderIds.UseExternalDeltaV, aerodynamics ? 1 : 0);
                cmd.SetComputeIntParam(triangleKernels, ShaderIds.ActiveCount, activeCount);
                cmd.SetComputeFloatParam(triangleKernels, ShaderIds.SubstepDt, h);
                cmd.SetComputeVectorParam(triangleKernels, ShaderIds.Wind, settings.wind);
                bool bodies = shapeMatching.Count > 0;
                int bodyRange = shapeMatching.IdRange;
                int bodyGroupsX = Math.Min(Math.Max(bodyRange, 1), SolverShaders.MaxGroupsPerDimension);
                int bodyGroupsY = (bodyRange + bodyGroupsX - 1) / bodyGroupsX;
                cmd.SetComputeIntParam(shapeMatchingKernels, ShaderIds.BodyCount, bodyRange);
                cmd.SetComputeIntParam(shapeMatchingKernels, ShaderIds.BodyGroupsX, bodyGroupsX);
                // Zero that the shader compiler cannot see, see ShapeMatching.compute.
                cmd.SetComputeIntParam(shapeMatchingKernels, ShaderIds.OpaqueZero, 0);
                cmd.SetComputeFloatParam(shapeMatchingKernels, ShaderIds.SubstepDt, h);

                cmd.BeginSample(SolverProfiling.Substeps);
                for (int substep = 0; substep < settings.substeps; substep++)
                {
                    if (aerodynamics)
                        cmd.DispatchCompute(triangleKernels, aerodynamicsKernel, particleGroups, 1, 1);
                    cmd.SetComputeIntParam(particleKernels, ShaderIds.FirstSubstep, substep == 0 ? 1 : 0);
                    if (distance)
                        cmd.SetComputeIntParam(distanceKernels, ShaderIds.SubstepCounter, (int)substepCounter);
                    substepCounter++;
                    cmd.DispatchCompute(particleKernels, predictKernel, particleGroups, 1, 1);

                    int substepInFrame = stepIndex * settings.substeps + substep;
                    cmd.SetComputeFloatParam(colliderKernels, ShaderIds.ColliderT0, substepInFrame / substepsInFrame);
                    cmd.SetComputeFloatParam(colliderKernels, ShaderIds.ColliderT1,
                        (substepInFrame + 1) / substepsInFrame);

                    for (int iteration = 0; iteration < settings.iterations; iteration++)
                    {
                        // Constraint groups are applied one after another (Flex §4.3).
                        if (distance)
                            RecordDistanceConstraints(cmd, iteration, particleGroups);

                        if (volumes)
                            RecordVolumeConstraints(cmd, iteration);

                        // With bodies, the contacts of every body are counted first, for the mass splitting.
                        if (bodies)
                        {
                            cmd.DispatchCompute(contactKernels, countContactsKernel, particleGroups, 1, 1);
                            if (colliders.Count > 0)
                            {
                                cmd.DispatchCompute(colliderKernels, countShapeContactsKernel, particleGroups, 1,
                                    1);
                            }
                        }
                        cmd.DispatchCompute(contactKernels, solveContactsKernel, particleGroups, 1, 1);
                        cmd.DispatchCompute(particleKernels, applyDeltasKernel, particleGroups, 1, 1);

                        if (colliders.Count > 0)
                            cmd.DispatchCompute(colliderKernels, collideShapesKernel, particleGroups, 1, 1);

                        if (settings.groundPlane)
                            cmd.DispatchCompute(particleKernels, collideGroundKernel, particleGroups, 1, 1);

                        // Shape matching last: the contacts moved body particles by impulses with the bodies'
                        // inverse masses (BodyInverseMass in Bodies.hlsl), which the fit turns into the motion of
                        // whole bodies.
                        if (bodies)
                        {
                            cmd.SetComputeIntParam(shapeMatchingKernels, ShaderIds.LastIteration,
                                iteration == settings.iterations - 1 ? 1 : 0);
                            cmd.DispatchCompute(shapeMatchingKernels, shapeMatchKernel, bodyGroupsX, bodyGroupsY, 1);
                        }
                    }

                    cmd.DispatchCompute(particleKernels, updateVelocitiesKernel, particleGroups, 1, 1);
                }
                cmd.EndSample(SolverProfiling.Substeps);
            }

            cmd.EndSample(SolverProfiling.Step);
        }

        // Gauss-Seidel over the colours, then Jacobi with mass splitting for the constraints beyond the colour budget
        // (see DistanceConstraints.compute).
        //
        // The colours always run in the same order. Each projection conserves momentum and angular momentum at the
        // positions it sees, but those already contain the corrections of the colours before it, which leaves a
        // second-order error in the angular momentum of a substep. In a skin under steady tension it always has the
        // same sign: a free-floating balloon at pressure 1.2 spins itself up to 1.8 rad/s (48 substeps, damping 1/s),
        // and on the ground it rolls away (open point in the roadmap). Running the colours backwards in every other
        // substep (symmetric Gauss-Seidel) cut that spin to 0.22 rad/s but was reverted: with one iteration per
        // substep the residual of a sweep sits in different places for the two directions, so it jumped back and
        // forth every substep, the velocity update turned the jumps into velocity, and chains and stiff cloth gained
        // energy (flag particles at 120 m/s, a hanging chain folded up).
        void RecordDistanceConstraints(CommandBuffer cmd, int iteration, int particleGroups)
        {
            cmd.SetComputeIntParam(distanceKernels, ShaderIds.FirstIteration, iteration == 0 ? 1 : 0);
            cmd.SetComputeIntParam(distanceKernels, ShaderIds.LastIteration,
                iteration == settings.iterations - 1 ? 1 : 0);
            for (int color = 0; color < distanceConstraints.ColorCount; color++)
            {
                (int start, int count) = distanceConstraints.ColorRange(color);
                if (count == 0)
                    continue;
                cmd.SetComputeIntParam(distanceKernels, ShaderIds.RangeStart, start);
                cmd.SetComputeIntParam(distanceKernels, ShaderIds.RangeCount, count);
                cmd.DispatchCompute(distanceKernels, solveColoredKernel, SolverShaders.GroupCount(count), 1, 1);
            }
            if (distanceConstraints.ColorCount > 0)
                cmd.DispatchCompute(particleKernels, applyDisplacementsKernel, particleGroups, 1, 1);

            int rest = distanceConstraints.JacobiCount;
            if (rest > 0)
            {
                cmd.SetComputeIntParam(distanceKernels, ShaderIds.RangeStart, distanceConstraints.JacobiStart);
                cmd.SetComputeIntParam(distanceKernels, ShaderIds.RangeCount, rest);
                cmd.DispatchCompute(distanceKernels, countDistanceKernel, SolverShaders.GroupCount(rest), 1, 1);
                cmd.DispatchCompute(distanceKernels, solveDistanceKernel, SolverShaders.GroupCount(rest), 1, 1);
                cmd.DispatchCompute(particleKernels, applyDeltasKernel, particleGroups, 1, 1);
            }
        }

        void EnsureWriteCapacity(int count)
        {
            if (writeSlotsCpu.Length >= count)
                return;

            int capacity = Mathf.Max(64, Mathf.NextPowerOfTwo(count));
            writeSlotsCpu = new int[capacity];
            writeStatesCpu = new ParticleState[capacity];
            writeSlots?.Release();
            writeStates?.Release();
            writeSlots = CreateBuffer(capacity, sizeof(uint), "WriteSlots");
            writeStates = CreateBuffer(capacity, ParticleState.Stride, "WriteStates");
        }

        // Particles of one group whose rest positions are closer than this times 2r never collide. Slightly above 1
        // so that mesh neighbours spaced exactly 2r apart are filtered despite rounding.
        const float RestFilterFactor = 1.1f;

        static GraphicsBuffer CreateBuffer(int count, int stride, string name) =>
            new(GraphicsBuffer.Target.Structured, count, stride) { name = "UnifiedSolver." + name };

        static bool IsFinite(Vector3 v) => float.IsFinite(v.x) && float.IsFinite(v.y) && float.IsFinite(v.z);

        void ThrowIfDisposed()
        {
            if (disposed)
                throw new ObjectDisposedException(nameof(SolverCore));
        }
    }
}
