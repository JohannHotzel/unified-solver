using System;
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
        readonly int writeKernel;
        readonly int predictKernel;
        readonly int applyDeltasKernel;
        readonly int collideGroundKernel;
        readonly int updateVelocitiesKernel;
        readonly int solveDistanceKernel;
        readonly int solveContactsKernel;
        readonly int collideShapesKernel;

        readonly NeighborGrid grid;
        readonly ColliderSet colliders = new();

        readonly GraphicsBuffer positions;      // float4: position, inverse mass
        readonly GraphicsBuffer prevPositions;  // float4: position at the start of the substep
        readonly GraphicsBuffer predicted;      // float4: predicted position, for the precise velocity update
                                                // (see UpdateVelocities in Particles.compute)
        readonly GraphicsBuffer stepStart;      // float4: position at the start of the step (friction anchors)
        readonly GraphicsBuffer velocities;     // float4: velocity, unused
        readonly GraphicsBuffer phases;         // int
        readonly GraphicsBuffer deltas;         // int4 per particle: fixed-point delta, contribution count
        readonly GraphicsBuffer activeSlots;    // uint, the first activeCount entries are valid

        GraphicsBuffer writeSlots;
        GraphicsBuffer writeStates;
        int[] writeSlotsCpu = Array.Empty<int>();
        ParticleState[] writeStatesCpu = Array.Empty<ParticleState>();

        readonly int[] activeSlotsCpu;
        int activeCount;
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
            collideGroundKernel = particleKernels.FindKernel("CollideGround");
            updateVelocitiesKernel = particleKernels.FindKernel("UpdateVelocities");
            solveDistanceKernel = distanceKernels.FindKernel("SolveDistanceConstraints");
            contactKernels = SolverShaders.LoadCompute(SolverShaders.ContactsPath);
            solveContactsKernel = contactKernels.FindKernel("SolveContacts");
            colliderKernels = SolverShaders.LoadCompute(SolverShaders.CollidersPath);
            collideShapesKernel = colliderKernels.FindKernel("CollideShapes");

            int capacity = settings.maxParticles;
            allocator = new ParticleAllocator(capacity);
            distanceConstraints = new DistanceConstraintSet(capacity);
            activeSlotsCpu = new int[capacity];

            positions = CreateBuffer(capacity, 16, "Positions");
            prevPositions = CreateBuffer(capacity, 16, "PrevPositions");
            predicted = CreateBuffer(capacity, 16, "PredictedPositions");
            stepStart = CreateBuffer(capacity, 16, "StepStartPositions");
            velocities = CreateBuffer(capacity, 16, "Velocities");
            phases = CreateBuffer(capacity, sizeof(int), "Phases");
            deltas = CreateBuffer(capacity * 4, sizeof(int), "Deltas");
            activeSlots = CreateBuffer(capacity, sizeof(uint), "ActiveSlots");
            grid = new NeighborGrid(capacity);

            // GPU memory starts undefined. Clear what kernels may read before a particle is written.
            var zeros4 = new Vector4[capacity];
            positions.SetData(zeros4);
            prevPositions.SetData(zeros4);
            predicted.SetData(zeros4);
            stepStart.SetData(zeros4);
            velocities.SetData(zeros4);
            phases.SetData(new int[capacity]);
            deltas.SetData(new int[capacity * 4]);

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

        // Read by the particle renderer. They describe the state after the last Simulate or Step call.
        internal GraphicsBuffer PositionBuffer => positions;
        internal GraphicsBuffer PhaseBuffer => phases;
        internal GraphicsBuffer ActiveSlotBuffer => activeSlots;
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
            activeSlots.Release();
            writeSlots?.Release();
            writeStates?.Release();
            distanceConstraints.Dispose();
            grid.Dispose();
            colliders.Dispose();
        }

        void Execute(int steps)
        {
            stopwatch.Restart();
            commands.Clear();

            bool recorded = RecordUploads(commands);
            if (steps > 0)
            {
                colliders.RecordUpload(commands);
                BindStepBuffers(commands);
                for (int i = 0; i < steps; i++)
                    RecordStep(commands, i, steps);
                recorded = true;
            }

            if (recorded)
                Graphics.ExecuteCommandBuffer(commands);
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
            bool recorded = distanceConstraints.RecordUpload(cmd);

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
            BindParticleBuffers(cmd, collideGroundKernel);
            BindParticleBuffers(cmd, updateVelocitiesKernel);
            BindContactBuffers(cmd);
            BindColliderBuffers(cmd);

            if (distanceConstraints.ConstraintBuffer != null)
            {
                cmd.SetComputeBufferParam(distanceKernels, solveDistanceKernel, ShaderIds.Positions, positions);
                cmd.SetComputeBufferParam(distanceKernels, solveDistanceKernel, ShaderIds.PrevPositions, prevPositions);
                cmd.SetComputeBufferParam(distanceKernels, solveDistanceKernel, ShaderIds.Deltas, deltas);
                cmd.SetComputeBufferParam(distanceKernels, solveDistanceKernel, ShaderIds.DistanceConstraints,
                    distanceConstraints.ConstraintBuffer);
                cmd.SetComputeBufferParam(distanceKernels, solveDistanceKernel, ShaderIds.DistanceLambdas,
                    distanceConstraints.LambdaBuffer);
            }
        }

        void BindContactBuffers(CommandBuffer cmd)
        {
            cmd.SetComputeBufferParam(contactKernels, solveContactsKernel, ShaderIds.Positions, positions);
            cmd.SetComputeBufferParam(contactKernels, solveContactsKernel, ShaderIds.PrevPositions, prevPositions);
            cmd.SetComputeBufferParam(contactKernels, solveContactsKernel, ShaderIds.StepStart, stepStart);
            cmd.SetComputeBufferParam(contactKernels, solveContactsKernel, ShaderIds.ActiveSlots, activeSlots);
            cmd.SetComputeBufferParam(contactKernels, solveContactsKernel, ShaderIds.Neighbors, grid.Neighbors);
            cmd.SetComputeBufferParam(contactKernels, solveContactsKernel, ShaderIds.NeighborCounts,
                grid.NeighborCounts);
            cmd.SetComputeBufferParam(contactKernels, solveContactsKernel, ShaderIds.Deltas, deltas);
        }

        void BindColliderBuffers(CommandBuffer cmd)
        {
            int k = collideShapesKernel;
            cmd.SetComputeBufferParam(colliderKernels, k, ShaderIds.Positions, positions);
            cmd.SetComputeBufferParam(colliderKernels, k, ShaderIds.PrevPositions, prevPositions);
            cmd.SetComputeBufferParam(colliderKernels, k, ShaderIds.ActiveSlots, activeSlots);
            cmd.SetComputeBufferParam(colliderKernels, k, ShaderIds.Colliders, colliders.ColliderBuffer);
            cmd.SetComputeBufferParam(colliderKernels, k, ShaderIds.SdfInfos, colliders.SdfInfoBuffer);
            cmd.SetComputeBufferParam(colliderKernels, k, ShaderIds.SdfValues, colliders.SdfValueBuffer);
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
            cmd.SetComputeBufferParam(particleKernels, kernel, ShaderIds.ActiveSlots, activeSlots);
        }

        // One step follows Flex Alg. 1 combined with Small Steps Alg. 1:
        //   collision detection once (neighbour lists and contacts with a margin, reused by all substeps),
        //   then per substep: predict → iterations × constraint groups (Jacobi, averaged, SOR) → update velocities.
        // stepIndex of stepCount: the position of this step in the frame, for the motion of kinematic shapes.
        void RecordStep(CommandBuffer cmd, int stepIndex, int stepCount)
        {
            cmd.BeginSample(SolverProfiling.Step);

            // Neighbour lists are built once per step from the positions at its start. The search radius adds a
            // margin to the contact distance 2r, so pairs that approach each other during the step are already
            // listed (Flex §9, Small Steps §4.2). Contacts themselves are evaluated in every substep.
            cmd.BeginSample(SolverProfiling.CollisionDetection);
            grid.RecordBuild(cmd, positions, phases, activeSlots, activeCount, settings.ContactSearchRadius);
            cmd.EndSample(SolverProfiling.CollisionDetection);

            if (activeCount > 0)
            {
                float h = settings.SubstepDeltaTime;
                int particleGroups = SolverShaders.GroupCount(activeCount);
                int constraintCount = distanceConstraints.HighWaterMark;

                cmd.SetComputeIntParam(particleKernels, ShaderIds.ActiveCount, activeCount);
                cmd.SetComputeFloatParam(particleKernels, ShaderIds.SubstepDt, h);
                cmd.SetComputeVectorParam(particleKernels, ShaderIds.Gravity, settings.gravity);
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
                cmd.SetComputeIntParam(distanceKernels, ShaderIds.ConstraintCount, constraintCount);
                cmd.SetComputeFloatParam(distanceKernels, ShaderIds.SubstepDt, h);
                cmd.SetComputeIntParam(colliderKernels, ShaderIds.ActiveCount, activeCount);
                cmd.SetComputeIntParam(colliderKernels, ShaderIds.ColliderCount, colliders.Count);
                cmd.SetComputeFloatParam(colliderKernels, ShaderIds.ParticleRadius, settings.particleRadius);
                cmd.SetComputeFloatParam(colliderKernels, ShaderIds.SubstepDt, h);
                cmd.SetComputeFloatParam(colliderKernels, ShaderIds.MaxDepenetrationSpeed,
                    settings.maxDepenetrationSpeed);
                float substepsInFrame = stepCount * settings.substeps;

                cmd.BeginSample(SolverProfiling.Substeps);
                for (int substep = 0; substep < settings.substeps; substep++)
                {
                    cmd.SetComputeIntParam(particleKernels, ShaderIds.FirstSubstep, substep == 0 ? 1 : 0);
                    cmd.DispatchCompute(particleKernels, predictKernel, particleGroups, 1, 1);

                    int substepInFrame = stepIndex * settings.substeps + substep;
                    cmd.SetComputeFloatParam(colliderKernels, ShaderIds.ColliderT0, substepInFrame / substepsInFrame);
                    cmd.SetComputeFloatParam(colliderKernels, ShaderIds.ColliderT1,
                        (substepInFrame + 1) / substepsInFrame);

                    for (int iteration = 0; iteration < settings.iterations; iteration++)
                    {
                        // Constraint groups are applied one after another (Flex §4.3).
                        if (constraintCount > 0)
                        {
                            cmd.SetComputeIntParam(distanceKernels, ShaderIds.FirstIteration, iteration == 0 ? 1 : 0);
                            cmd.DispatchCompute(distanceKernels, solveDistanceKernel,
                                SolverShaders.GroupCount(constraintCount), 1, 1);
                            cmd.DispatchCompute(particleKernels, applyDeltasKernel, particleGroups, 1, 1);
                        }

                        cmd.DispatchCompute(contactKernels, solveContactsKernel, particleGroups, 1, 1);
                        cmd.DispatchCompute(particleKernels, applyDeltasKernel, particleGroups, 1, 1);

                        if (colliders.Count > 0)
                            cmd.DispatchCompute(colliderKernels, collideShapesKernel, particleGroups, 1, 1);

                        if (settings.groundPlane)
                            cmd.DispatchCompute(particleKernels, collideGroundKernel, particleGroups, 1, 1);
                    }

                    cmd.DispatchCompute(particleKernels, updateVelocitiesKernel, particleGroups, 1, 1);
                }
                cmd.EndSample(SolverProfiling.Substeps);
            }

            cmd.EndSample(SolverProfiling.Step);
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
