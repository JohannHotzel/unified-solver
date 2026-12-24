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
        readonly ComputeShader fluidKernels;
        readonly int writeKernel;
        readonly int setGasTemperaturesKernel;
        readonly int predictStepKernel;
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
        readonly int fluidLambdasKernel;
        readonly int fluidDeltasKernel;
        readonly int fluidVorticityNormalsKernel;
        readonly int fluidForcesKernel;
        readonly int drainKernel;
        readonly int updateGasTemperaturesKernel;
        readonly int advectDiffuseKernel;
        readonly int writeDiffuseKernel;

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
        readonly GraphicsBuffer displacements;  // float4 per particle: corrections of the distance colour sweep
        readonly GraphicsBuffer activeSlots;    // uint, the first activeCount entries are valid
        readonly GraphicsBuffer restPositions;  // float4: rest position, w 1 if set (self-collision filter)
        readonly GraphicsBuffer externalDeltaV; // float4: velocity change from aerodynamics, per substep
        readonly GraphicsBuffer gasStates;      // float4: vortex strength of gas (Flex Eq. 31), temperature
        readonly GraphicsBuffer gasSmoke;       // uint: 1 if a diffuse particle came within h since the drain pass

        // Per sorted index (see NeighborGrid): copies in grid order for the kernels with neighbour loops, and their
        // results.
        readonly GraphicsBuffer sortedPrevPositions;
        readonly GraphicsBuffer sortedStepStart;
        readonly GraphicsBuffer sortedVelocities;
        readonly GraphicsBuffer sortedGasStates;
        readonly GraphicsBuffer contactCounts;  // uint: active contacts, see Contacts.compute
        readonly GraphicsBuffer fluidDensities; // float: density / rest density of fluid particles (Fluids.compute)
        readonly GraphicsBuffer fluidLambdas;   // float: lambda of the density constraint
        readonly GraphicsBuffer fluidNormals;   // float4: surface normal of Akinci et al. 2013
        readonly GraphicsBuffer fluidVorticity; // float4: vorticity, w its length
        readonly GraphicsBuffer fluidAllowed;   // float: compression of a fluid particle that may outlast the substep
        readonly GraphicsBuffer fluidBoundary;  // float4: density of the shapes at a fluid particle and its gradient
        int densityCount;                       // particles with a density from the last step

        readonly DiffuseParticleSet diffuse;
        readonly FoamParticleSet foam;
        readonly GasHeaterSet heaters = new();
        readonly Vector4[] restPositionsCpu;
        bool restPositionsDirty;
        readonly bool[] kinematic;              // inverse mass 0, as last written; drives the constraint colouring
        readonly bool[] fluid;                  // fluid phase flag, as last written
        int fluidCount;
        readonly bool[] gas;                    // fluid and gas phase flags, as last written
        int gasCount;
        readonly bool[] needsSmoke;             // gas with the needs-smoke flag, as last written
        int needsSmokeCount;
        readonly DrainSet drains = new();
        readonly ParticleGrab grab;
        readonly int[] writeEpochs;             // drain epoch at the last write of each slot, see ProcessDrained
        readonly List<int> drainedSlots = new();
        float fluidConstantsRadius = -1f;       // particle radius the fluid constants below were computed for
        double fluidRestDensity;                // n0, FluidKernels.RestDensity
        double fluidGradientSum;                // G = sum |grad C|^2 at rest density, per unit inverse mass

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
            setGasTemperaturesKernel = particleKernels.FindKernel("SetGasTemperatures");
            predictStepKernel = particleKernels.FindKernel("PredictStep");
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
            fluidKernels = SolverShaders.LoadCompute(SolverShaders.FluidsPath);
            fluidLambdasKernel = fluidKernels.FindKernel("FluidLambdas");
            fluidDeltasKernel = fluidKernels.FindKernel("FluidDeltas");
            fluidVorticityNormalsKernel = fluidKernels.FindKernel("FluidVorticityNormals");
            fluidForcesKernel = fluidKernels.FindKernel("FluidForces");
            drainKernel = fluidKernels.FindKernel("DrainParticles");
            updateGasTemperaturesKernel = fluidKernels.FindKernel("UpdateGasTemperatures");
            advectDiffuseKernel = fluidKernels.FindKernel("AdvectDiffuse");
            writeDiffuseKernel = fluidKernels.FindKernel("WriteDiffuseParticles");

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
            fluid = new bool[capacity];
            gas = new bool[capacity];
            needsSmoke = new bool[capacity];
            writeEpochs = new int[capacity];

            positions = CreateBuffer(capacity, 16, "Positions");
            prevPositions = CreateBuffer(capacity, 16, "PrevPositions");
            predicted = CreateBuffer(capacity, 16, "PredictedPositions");
            stepStart = CreateBuffer(capacity, 16, "StepStartPositions");
            velocities = CreateBuffer(capacity, 16, "Velocities");
            phases = CreateBuffer(capacity, sizeof(int), "Phases");
            deltas = CreateBuffer(capacity * 4, sizeof(int), "Deltas");
            displacements = CreateBuffer(capacity, 16, "Displacements");
            activeSlots = CreateBuffer(capacity, sizeof(uint), "ActiveSlots");
            restPositions = CreateBuffer(capacity, 16, "RestPositions");
            externalDeltaV = CreateBuffer(capacity, 16, "ExternalDeltaV");
            sortedPrevPositions = CreateBuffer(capacity, 16, "SortedPrevPositions");
            sortedStepStart = CreateBuffer(capacity, 16, "SortedStepStart");
            sortedVelocities = CreateBuffer(capacity, 16, "SortedVelocities");
            sortedGasStates = CreateBuffer(capacity, 16, "SortedGasStates");
            contactCounts = CreateBuffer(capacity, sizeof(uint), "ContactCounts");
            fluidDensities = CreateBuffer(capacity, sizeof(float), "FluidDensities");
            fluidLambdas = CreateBuffer(capacity, sizeof(float), "FluidLambdas");
            fluidNormals = CreateBuffer(capacity, 16, "FluidNormals");
            fluidVorticity = CreateBuffer(capacity, 16, "FluidVorticity");
            fluidAllowed = CreateBuffer(capacity, sizeof(float), "FluidAllowed");
            fluidBoundary = CreateBuffer(capacity, 16, "FluidBoundary");
            gasStates = CreateBuffer(capacity, 16, "GasStates");
            gasSmoke = CreateBuffer(capacity, sizeof(uint), "GasSmoke");
            diffuse = new DiffuseParticleSet(settings.maxDiffuseParticles);
            foam = new FoamParticleSet(settings.foam.maxParticles);
            grid = new NeighborGrid(capacity);
            grab = new ParticleGrab();

            // GPU memory starts undefined. Clear what kernels may read before a particle is written.
            var zeros4 = new Vector4[capacity];
            positions.SetData(zeros4);
            prevPositions.SetData(zeros4);
            predicted.SetData(zeros4);
            stepStart.SetData(zeros4);
            velocities.SetData(zeros4);
            restPositions.SetData(zeros4);
            externalDeltaV.SetData(zeros4);
            fluidNormals.SetData(zeros4);
            fluidVorticity.SetData(zeros4);
            fluidBoundary.SetData(zeros4);
            gasStates.SetData(zeros4);
            gasSmoke.SetData(new uint[capacity]);
            fluidDensities.SetData(new float[capacity]);
            fluidLambdas.SetData(new float[capacity]);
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

        /// <summary>Number of allocated particles with the <see cref="ParticlePhase.Fluid"/> flag, as written.</summary>
        public int FluidParticleCount => fluidCount;

        /// <summary>
        /// Number of allocated particles with both the <see cref="ParticlePhase.Fluid"/> and the
        /// <see cref="ParticlePhase.Gas"/> flag, as written. They are included in <see cref="FluidParticleCount"/>.
        /// </summary>
        public int GasParticleCount => gasCount;

        /// <summary>Size of the pool of diffuse particles, <see cref="SolverSettings.maxDiffuseParticles"/>.</summary>
        public int DiffuseParticleCapacity => diffuse.Capacity;

        /// <summary>Diffuse particles emitted so far, including those that were replaced or never fit.</summary>
        public long DiffuseParticlesEmitted => diffuse.EmittedCount;

        public int GasHeaterCount => heaters.Count;

        public int DrainCount => drains.Count;

        /// <summary>
        /// Raised with the slots of fluid particles that entered a drain (see <see cref="SetDrains"/>), and of gas
        /// with <see cref="ParticlePhase.NeedsSmoke"/> that no diffuse particle came near during a simulated frame.
        /// Drains act on the GPU and are read back asynchronously, so this arrives one or a few frames later (or
        /// immediately after <see cref="ProcessDrainedParticles"/>). Until then, and until their owner frees them,
        /// drained particles stay allocated but are parked: kinematic, hidden and no longer fluid, far away from
        /// everything. Only slots that still hold the drained particle are reported: a slot that was written or freed
        /// since is not. The owner of the particles frees them; <see cref="FluidInstance"/> does this for its own.
        /// </summary>
        public event Action<IReadOnlyList<int>> ParticlesDrained;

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
        /// Grid order and neighbour lists of the last step, read by the fluid surface renderer. If the solver holds
        /// fluid, <see cref="NeighborGrid.SortedPositions"/> are the positions at the end of that step.
        /// </summary>
        internal NeighborGrid Grid => grid;

        /// <summary>
        /// Unit normal per particle of a triangle mesh, updated after the steps of each frame and after uploads.
        /// </summary>
        internal GraphicsBuffer NormalBuffer => triangleMeshes.Normals;

        /// <summary>Body states (pose, render transform) by body id, see Bodies.hlsl. Replaced when it grows.</summary>
        internal GraphicsBuffer BodyStateBuffer => shapeMatching.States;
        internal int ActiveCount => activeCount;

        /// <summary>
        /// The ring of <see cref="DiffuseParticleCapacity"/> diffuse particles (at least one entry), read by the smoke
        /// renderer. Dead entries have age &gt;= lifetime.
        /// </summary>
        internal GraphicsBuffer DiffuseBuffer => diffuse.Buffer;

        /// <summary>Whether a diffuse particle may be alive after the last step: false lets renderers skip work.</summary>
        internal bool HasDiffuseParticles => diffuse.MayBeAlive(stats.SimulatedTime);

        /// <summary>Spray, foam and bubbles, set up by <see cref="SolverSettings.foam"/>.</summary>
        internal FoamParticleSet Foam => foam;

        /// <summary>Whether spray, foam or bubbles may be alive after the last step.</summary>
        internal bool HasFoam => foam.MayBeAlive(stats.SimulatedTime);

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
                if (grab.Holds(slot))
                    grab.End();
                kinematic[slot] = false;
                writeEpochs[slot] = drains.Epoch;
                if (fluid[slot])
                {
                    fluid[slot] = false;
                    fluidCount--;
                }
                if (gas[slot])
                {
                    gas[slot] = false;
                    gasCount--;
                }
                if (needsSmoke[slot])
                {
                    needsSmoke[slot] = false;
                    needsSmokeCount--;
                }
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
            if (grab.HoldsBody(body))
                grab.End();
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
                int slot = slots[i];
                bool isKinematic = states[i].inverseMass == 0f;
                if (kinematic[slot] != isKinematic)
                {
                    kinematic[slot] = isKinematic;
                    distanceConstraints.MarkColoringDirty();
                }
                bool isFluid = (states[i].phase & ParticlePhase.Fluid) != 0;
                if (fluid[slot] != isFluid)
                {
                    fluid[slot] = isFluid;
                    fluidCount += isFluid ? 1 : -1;
                }
                bool isGas = isFluid && (states[i].phase & ParticlePhase.Gas) != 0;
                if (gas[slot] != isGas)
                {
                    gas[slot] = isGas;
                    gasCount += isGas ? 1 : -1;
                }
                bool isNeedsSmoke = isGas && (states[i].phase & ParticlePhase.NeedsSmoke) != 0;
                if (needsSmoke[slot] != isNeedsSmoke)
                {
                    needsSmoke[slot] = isNeedsSmoke;
                    needsSmokeCount += isNeedsSmoke ? 1 : -1;
                }
                writeEpochs[slot] = drains.Epoch;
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

        /// <summary>
        /// Replaces the drains: boxes in solver space that take the fluid particles entering them out of the
        /// simulation, checked once per simulated frame. See <see cref="ParticlesDrained"/>.
        /// </summary>
        public void SetDrains(ReadOnlySpan<SolverDrainShape> shapes)
        {
            ThrowIfDisposed();
            drains.Set(shapes);
        }

        /// <summary>
        /// Replaces the gas heaters: boxes in solver space that heat the gas particles inside them to their temperature
        /// (Flex §7.2), checked once per step before the gas cools by <see cref="SolverSettings.gasCooling"/>.
        /// </summary>
        public void SetGasHeaters(ReadOnlySpan<SolverGasHeaterShape> shapes)
        {
            ThrowIfDisposed();
            heaters.Set(shapes);
        }

        /// <summary>
        /// Sets the temperature of gas particles, in [0, 1]: it scales their gravity by -<see
        /// cref="SolverSettings.gasBuoyancy"/> T. The upload happens immediately; write the particles first, because
        /// <see cref="WriteParticles"/> resets the temperature and the vortex strength to 0. List each slot at most once.
        /// </summary>
        public void SetGasTemperatures(ReadOnlySpan<int> slots, float temperature)
        {
            ThrowIfDisposed();
            if (!(temperature >= 0f && temperature <= 1f))
                throw new ArgumentOutOfRangeException(nameof(temperature), "the temperature must be in [0, 1]");
            foreach (int slot in slots)
            {
                if (!allocator.IsAllocated(slot))
                    throw new ArgumentException($"slot {slot} is not allocated", nameof(slots));
            }

            int n = slots.Length;
            if (n == 0)
                return;
            EnsureWriteCapacity(n);
            slots.CopyTo(writeSlotsCpu);

            commands.Clear();
            commands.SetBufferData(writeSlots, writeSlotsCpu, 0, 0, n);
            commands.SetComputeBufferParam(particleKernels, setGasTemperaturesKernel, ShaderIds.WriteSlots, writeSlots);
            commands.SetComputeBufferParam(particleKernels, setGasTemperaturesKernel, ShaderIds.GasStates, gasStates);
            commands.SetComputeIntParam(particleKernels, ShaderIds.WriteCount, n);
            commands.SetComputeFloatParam(particleKernels, ShaderIds.WriteTemperature, temperature);
            commands.DispatchCompute(particleKernels, setGasTemperaturesKernel, SolverShaders.GroupCount(n), 1, 1);
            Graphics.ExecuteCommandBuffer(commands);
        }

        /// <summary>
        /// Adds diffuse particles (Flex §7.2.1) to the pool, uploaded with the next step. They live until their age
        /// reaches their lifetime; when the pool of <see cref="DiffuseParticleCapacity"/> is full, new particles replace
        /// the oldest.
        /// </summary>
        public void EmitDiffuseParticles(ReadOnlySpan<DiffuseParticle> particles)
        {
            ThrowIfDisposed();
            diffuse.Emit(particles, stats.SimulatedTime);
        }

        /// <summary>
        /// Reads the whole pool of diffuse particles back from the GPU, in ring order, dead ones included. Synchronous and
        /// slow: for tests and tools.
        /// </summary>
        public void ReadDiffuseParticles(DiffuseParticle[] destination)
        {
            ThrowIfDisposed();
            if (destination == null)
                throw new ArgumentNullException(nameof(destination));
            if (destination.Length < diffuse.Capacity)
                throw new ArgumentException("destination is smaller than the diffuse capacity", nameof(destination));
            if (diffuse.Capacity > 0)
                diffuse.Buffer.GetData(destination, 0, 0, diffuse.Capacity);
        }

        /// <summary>
        /// Reads the gas state of every slot: xyz the vortex strength (Flex Eq. 31) in 1/s², w the temperature.
        /// Synchronous and slow: for tests.
        /// </summary>
        internal void ReadGasStates(Vector4[] destination)
        {
            ThrowIfDisposed();
            if (destination == null || destination.Length < ParticleCapacity)
                throw new ArgumentException("destination is smaller than the particle capacity", nameof(destination));
            gasStates.GetData(destination, 0, 0, ParticleCapacity);
        }

        /// <summary>Overwrites the gas state of every slot, see <see cref="ReadGasStates"/>. For tests.</summary>
        internal void WriteGasStates(Vector4[] source)
        {
            ThrowIfDisposed();
            if (source == null || source.Length < ParticleCapacity)
                throw new ArgumentException("source is smaller than the particle capacity", nameof(source));
            gasStates.SetData(source, 0, 0, ParticleCapacity);
        }

        /// <summary>
        /// Finds the particle a ray hits first, in solver space. Solids are preferred: fluid is only picked where no
        /// solid lies behind it, and gas never. Particles count as spheres slightly larger than their radius, so the
        /// gaps between the particles of a cloth close. Reads the particles back from the GPU: call it on a click, not
        /// every frame.
        /// </summary>
        public bool TryPickParticle(Ray ray, out int slot, out Vector3 position)
        {
            ThrowIfDisposed();
            const float PickRadiusFactor = 1.3f;
            float radius = PickRadiusFactor * settings.particleRadius;
            (Vector4[] x, int[] phase) = ReadPositionsAndPhases();
            slot = -1;
            position = default;
            float nearest = float.PositiveInfinity;
            bool nearestIsFluid = true;
            Vector3 direction = ray.direction;
            for (int i = 0; i < x.Length; i++)
            {
                if (!allocator.IsAllocated(i) || x[i].w <= 0f || gas[i])
                    continue;
                bool isFluid = (phase[i] & ParticlePhase.Fluid) != 0;
                if (isFluid && !nearestIsFluid)
                    continue;
                Vector3 offset = (Vector3)x[i] - ray.origin;
                float along = Vector3.Dot(offset, direction);
                float half = radius * radius - (offset - along * direction).sqrMagnitude;
                if (half < 0f || along < 0f)
                    continue;
                float distance = along - Mathf.Sqrt(half);
                if (distance >= nearest && isFluid == nearestIsFluid)
                    continue;
                nearest = distance;
                nearestIsFluid = isFluid;
                slot = i;
                position = x[i];
            }
            return slot >= 0;
        }

        /// <summary>
        /// Holds what the particle in <paramref name="slot"/> belongs to and drags it towards <see cref="GrabTarget"/>
        /// until <see cref="ReleaseGrab"/>: a rigid body as a whole at that particle; cloth and ropes at the particles
        /// around it, soft bodies at a third of them; of loose particles (sand, fluid) a handful. The force is limited
        /// by the mass of the held object, see <see cref="GrabSettings"/>. Returns the held point, which is also the
        /// first target. One thing is held at a time; it is let go when one of its held particles is freed. Kinematic
        /// particles cannot be held. Reads the particles back from the GPU.
        /// </summary>
        public Vector3 Grab(int slot, GrabSettings grabSettings)
        {
            ThrowIfDisposed();
            if ((uint)slot >= (uint)ParticleCapacity || !allocator.IsAllocated(slot))
                throw new ArgumentException($"slot {slot} is not allocated", nameof(slot));
            (Vector4[] x, int[] phase) = ReadPositionsAndPhases();
            if (x[slot].w <= 0f)
                throw new ArgumentException($"particle {slot} is kinematic", nameof(slot));
            grabSettings.Validate();

            int body = shapeMatching.BodyOf(slot);
            var held = new List<int> { slot };
            double mass = 0.0;
            float damping = grabSettings.damping;
            int anchors = 1;
            bool rigid = body >= 0 && !shapeMatching.GetProperties(body).IsSoft;
            if (rigid)
            {
                foreach (int s in shapeMatching.GetSlots(body))
                {
                    mass += 1.0 / x[s].w;
                    if (s != slot)
                        held.Add(s);
                }
            }
            else
            {
                float patch = grabSettings.patchRadius * settings.particleRadius;
                IEnumerable<int> candidates;
                if (body >= 0)
                {
                    int[] bodySlots = shapeMatching.GetSlots(body);
                    foreach (int s in bodySlots)
                        mass += 1.0 / x[s].w;
                    candidates = bodySlots;
                    // The patch hangs on the body by the springs of its own particles. Pulling the body at the
                    // acceleration a, the share f of its particles is drawn out of it by about a compliance / f, 0.5 m
                    // for a tenth of the body at 50 m/s² and 1e-3 s². A third still stretches visibly.
                    float[] distances = Array.ConvertAll(bodySlots, s => Vector3.Distance(x[s], x[slot]));
                    Array.Sort(distances);
                    patch = Mathf.Max(patch, distances[(distances.Length - 1) / 3]);
                }
                else
                {
                    int[] roots = distanceConstraints.ConnectedComponents(kinematic);
                    var connected = new List<int>();
                    var sizes = new int[roots.Length];
                    for (int s = 0; s < roots.Length; s++)
                    {
                        sizes[roots[s]]++;
                        if (roots[s] == roots[slot])
                        {
                            connected.Add(s);
                            mass += 1.0 / x[s].w;
                        }
                    }
                    if (connected.Count == 1)
                    {
                        // Loose particles of the same kind around it.
                        patch = grabSettings.handfulRadius * settings.particleRadius;
                        damping = grabSettings.handfulDamping;
                        for (int s = 0; s < roots.Length; s++)
                        {
                            if (s != slot && phase[s] == phase[slot] && x[s].w > 0f && sizes[roots[s]] == 1 &&
                                allocator.IsAllocated(s) && shapeMatching.BodyOf(s) < 0 &&
                                Vector3.Distance(x[s], x[slot]) <= patch)
                            {
                                connected.Add(s);
                                mass += 1.0 / x[s].w;
                            }
                        }
                    }
                    candidates = connected;
                }
                foreach (int s in candidates)
                {
                    if (s != slot && Vector3.Distance(x[s], x[slot]) <= patch)
                        held.Add(s);
                }
                anchors = held.Count;
            }

            var point = Vector3.zero;
            float anchorMass = 0f;
            for (int i = 0; i < anchors; i++)
            {
                float m = 1f / x[held[i]].w;
                point += m * ((Vector3)x[held[i]] - (Vector3)x[slot]);
                anchorMass += m;
            }
            point = (Vector3)x[slot] + point / anchorMass;
            grab.Begin(held.ToArray(), anchors, rigid ? body : -1, point,
                (float)(mass * grabSettings.maxAcceleration), damping, grabSettings);
            return point;
        }

        /// <summary>Whether something is held, see <see cref="Grab"/>.</summary>
        public bool IsGrabbing => grab.Active;

        /// <summary>
        /// Where the held point is dragged, in solver space. The target moves evenly from its last value to this one
        /// over the next simulated frame.
        /// </summary>
        public Vector3 GrabTarget
        {
            get => grab.Target;
            set
            {
                if (!IsFinite(value))
                    throw new ArgumentException("the target must be finite", nameof(value));
                grab.Target = value;
            }
        }

        /// <summary>Lets go of what <see cref="Grab"/> holds. It keeps its velocity.</summary>
        public void ReleaseGrab() => grab.End();

        (Vector4[] positions, int[] phases) ReadPositionsAndPhases()
        {
            var x = new Vector4[ParticleCapacity];
            var phase = new int[ParticleCapacity];
            positions.GetData(x);
            phases.GetData(phase);
            return (x, phase);
        }

        /// <summary>
        /// Waits for the read back of all drained particles so far and raises <see cref="ParticlesDrained"/>.
        /// Simulate does this without waiting; tests call it to be exact.
        /// </summary>
        public void ProcessDrainedParticles()
        {
            ThrowIfDisposed();
            ProcessDrained(wait: true);
        }

        /// <summary>
        /// Reads the density of every slot after the last step back from the GPU, as a fraction of the rest density:
        /// the value the density constraint of a fluid particle saw in the last iteration (0 for other particles).
        /// Synchronous and slow: for tests and tools.
        /// </summary>
        public void ReadFluidDensities(float[] destination)
        {
            ThrowIfDisposed();
            if (destination == null)
                throw new ArgumentNullException(nameof(destination));
            if (destination.Length < ParticleCapacity)
                throw new ArgumentException("destination is smaller than the particle capacity", nameof(destination));
            Array.Clear(destination, 0, destination.Length);
            var slots = new uint[densityCount];
            var densities = new float[densityCount];
            grid.SortedSlots.GetData(slots, 0, 0, densityCount);
            fluidDensities.GetData(densities, 0, 0, densityCount);
            for (int i = 0; i < densityCount; i++)
                destination[slots[i]] = densities[i];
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
            sortedPrevPositions.Release();
            sortedStepStart.Release();
            sortedVelocities.Release();
            sortedGasStates.Release();
            contactCounts.Release();
            displacements.Release();
            activeSlots.Release();
            writeSlots?.Release();
            writeStates?.Release();
            restPositions.Release();
            externalDeltaV.Release();
            fluidDensities.Release();
            fluidLambdas.Release();
            fluidNormals.Release();
            fluidVorticity.Release();
            fluidAllowed.Release();
            fluidBoundary.Release();
            gasStates.Release();
            gasSmoke.Release();
            diffuse.Dispose();
            foam.Dispose();
            heaters.Dispose();
            drains.Dispose();
            distanceConstraints.Dispose();
            triangleMeshes.Dispose();
            shapeMatching.Dispose();
            grid.Dispose();
            colliders.Dispose();
            grab.Dispose();
        }

        void Execute(int steps)
        {
            stopwatch.Restart();
            distanceConstraints.ProcessBrokenReadbacks(wait: false);
            ProcessDrained(wait: false);
            commands.Clear();

            bool recorded = RecordUploads(commands);
            bool readBroken = steps > 0 && distanceConstraints.HasBreakable;
            bool drain = steps > 0 && (drains.Count > 0 || needsSmokeCount > 0) && fluidCount > 0 && activeCount > 0;
            if (steps > 0)
            {
                colliders.RecordUpload(commands);
                if (readBroken)
                    distanceConstraints.RecordClearBrokenList(commands);
                BindStepBuffers(commands);
                for (int i = 0; i < steps; i++)
                    RecordStep(commands, i, steps);
                if (drain)
                    RecordDrains(commands);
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
            if (drain)
                drains.RequestReadback();
            if (steps > 0)
                grab.EndFrame();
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
            recorded |= diffuse.RecordUpload(cmd, fluidKernels, writeDiffuseKernel);
            heaters.RecordUpload(cmd);
            grab.RecordUpload(cmd);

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
            BindParticleBuffers(cmd, predictStepKernel);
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

            if (fluidCount > 0)
            {
                foreach (int k in new[]
                         {
                             fluidLambdasKernel, fluidDeltasKernel, fluidVorticityNormalsKernel, fluidForcesKernel,
                         })
                {
                    BindFluidBuffers(cmd, k);
                }
            }

            if (gasCount > 0)
            {
                BindFluidBuffers(cmd, updateGasTemperaturesKernel);
                cmd.SetComputeBufferParam(fluidKernels, updateGasTemperaturesKernel, ShaderIds.GasHeaters,
                    heaters.Buffer);
            }

            BindFluidBuffers(cmd, advectDiffuseKernel);
            cmd.SetComputeBufferParam(fluidKernels, advectDiffuseKernel, ShaderIds.DiffuseParticles, diffuse.Buffer);
            cmd.SetComputeBufferParam(fluidKernels, advectDiffuseKernel, ShaderIds.Colliders, colliders.ColliderBuffer);
            cmd.SetComputeBufferParam(fluidKernels, advectDiffuseKernel, ShaderIds.SdfInfos, colliders.SdfInfoBuffer);
            cmd.SetComputeBufferParam(fluidKernels, advectDiffuseKernel, ShaderIds.SdfValues, colliders.SdfValueBuffer);
            cmd.SetComputeBufferParam(fluidKernels, advectDiffuseKernel, ShaderIds.CellStarts, grid.CellStarts);
            cmd.SetComputeBufferParam(fluidKernels, advectDiffuseKernel, ShaderIds.SortedStepStart, sortedStepStart);
            cmd.SetComputeBufferParam(fluidKernels, advectDiffuseKernel, ShaderIds.GasSmoke, gasSmoke);

            foam.Bind(cmd, grid, sortedStepStart, sortedVelocities, fluidNormals, colliders);

            ComputeShader m = shapeMatchingKernels;
            cmd.SetComputeBufferParam(m, shapeMatchKernel, ShaderIds.Positions, positions);
            cmd.SetComputeBufferParam(m, shapeMatchKernel, ShaderIds.Bodies, shapeMatching.Bodies);
            cmd.SetComputeBufferParam(m, shapeMatchKernel, ShaderIds.BodyParticles, shapeMatching.BodyParticles);
            cmd.SetComputeBufferParam(m, shapeMatchKernel, ShaderIds.BodyRestOffsets, shapeMatching.RestOffsets);
            cmd.SetComputeBufferParam(m, shapeMatchKernel, ShaderIds.BodyDeviations, shapeMatching.Deviations);
            cmd.SetComputeBufferParam(m, shapeMatchKernel, ShaderIds.BodyStates, shapeMatching.States);
            cmd.SetComputeBufferParam(m, shapeMatchKernel, ShaderIds.BodyContacts, shapeMatching.BodyContacts);

            if (grab.Active)
                grab.Bind(cmd, positions, prevPositions, predicted, velocities, shapeMatching.States);
        }

        void BindFluidBuffers(CommandBuffer cmd, int kernel)
        {
            ComputeShader f = fluidKernels;
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.Positions, positions);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.PrevPositions, prevPositions);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.Predicted, predicted);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.Velocities, velocities);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.Phases, phases);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.ActiveSlots, activeSlots);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.Neighbors, grid.Neighbors);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.NeighborCounts, grid.NeighborCounts);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.FluidDensities, fluidDensities);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.FluidLambdas, fluidLambdas);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.SortedSlots, grid.SortedSlots);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.SortedPositions, grid.SortedPositions);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.SortedPhases, grid.SortedPhases);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.SortedVelocities, sortedVelocities);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.FluidNormals, fluidNormals);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.FluidVorticity, fluidVorticity);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.SortedGasStates, sortedGasStates);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.FluidBoundary, fluidBoundary);
            cmd.SetComputeBufferParam(f, kernel, ShaderIds.GasStates, gasStates);
            if (kernel == fluidLambdasKernel)
            {
                cmd.SetComputeBufferParam(f, kernel, ShaderIds.FluidAllowed, fluidAllowed);
                cmd.SetComputeBufferParam(f, kernel, ShaderIds.SortedPrevPositions, sortedPrevPositions);
                // The shapes count in the density (ShapesDensity in Fluids.compute).
                cmd.SetComputeBufferParam(f, kernel, ShaderIds.Colliders, colliders.ColliderBuffer);
                cmd.SetComputeBufferParam(f, kernel, ShaderIds.SdfInfos, colliders.SdfInfoBuffer);
                cmd.SetComputeBufferParam(f, kernel, ShaderIds.SdfValues, colliders.SdfValueBuffer);
            }
        }

        // Once per simulated frame, after the steps: fluid particles inside a drain are parked and listed for the
        // read back (DrainParticles in Fluids.compute).
        void RecordDrains(CommandBuffer cmd)
        {
            drains.RecordBeginPass(cmd);
            BindFluidBuffers(cmd, drainKernel);
            cmd.SetComputeBufferParam(fluidKernels, drainKernel, ShaderIds.Drains, drains.DrainBuffer);
            cmd.SetComputeBufferParam(fluidKernels, drainKernel, ShaderIds.DrainedList, drains.DrainedList);
            cmd.SetComputeBufferParam(fluidKernels, drainKernel, ShaderIds.GasSmoke, gasSmoke);
            cmd.SetComputeIntParam(fluidKernels, ShaderIds.DrainCount, drains.Count);
            cmd.SetComputeIntParam(fluidKernels, ShaderIds.DrainedListCapacity, DrainSet.ListCapacity);
            cmd.SetComputeIntParam(fluidKernels, ShaderIds.ActiveCount, activeCount);
            // Parked particles get cells of their own: farther apart than any search radius.
            cmd.SetComputeFloatParam(fluidKernels, ShaderIds.ParkSpacing,
                2f * Mathf.Max(settings.ContactSearchRadius, settings.FluidSearchRadius));
            cmd.DispatchCompute(fluidKernels, drainKernel, SolverShaders.GroupCount(activeCount), 1, 1);
        }

        // Hands the drained particles of finished read backs to the owners. A slot counts only if it was neither
        // written nor freed after the drain pass that found it was recorded: every write and free stamps the slot
        // with the number of passes recorded so far, and the pass of epoch e was the e-th.
        void ProcessDrained(bool wait)
        {
            if (!drains.HasPendingReadbacks)
                return;
            drainedSlots.Clear();
            drains.ProcessReadbacks(wait, (slot, epoch) =>
            {
                if (allocator.IsAllocated(slot) && writeEpochs[slot] < epoch)
                {
                    // Reported once: the stamp now marks it as handled.
                    writeEpochs[slot] = int.MaxValue;
                    drainedSlots.Add(slot);
                }
            });
            if (drainedSlots.Count > 0)
                ParticlesDrained?.Invoke(drainedSlots);
        }

        // Rest density and reference gradient sum of the fluid for the current particle radius (FluidKernels).
        void UpdateFluidConstants()
        {
            if (fluidConstantsRadius == settings.particleRadius)
                return;
            fluidConstantsRadius = settings.particleRadius;
            double h = settings.FluidKernelRadius;
            double spacing = 2.0 * settings.particleRadius;
            fluidRestDensity = FluidKernels.RestDensity(h, spacing);
            fluidGradientSum = FluidKernels.ReferenceGradientSum(h, spacing) / (fluidRestDensity * fluidRestDensity);
        }

        // Uniforms of the fluid kernels for one step.
        void SetFluidParameters(CommandBuffer cmd, float substepDt)
        {
            UpdateFluidConstants();
            ComputeShader f = fluidKernels;
            double h = settings.FluidKernelRadius;
            cmd.SetComputeIntParam(f, ShaderIds.ActiveCount, activeCount);
            cmd.SetComputeFloatParam(f, ShaderIds.KernelRadius, (float)h);
            cmd.SetComputeFloatParam(f, ShaderIds.Poly6Coefficient, (float)(315.0 / (64.0 * Math.PI * h * h * h)));
            cmd.SetComputeFloatParam(f, ShaderIds.SpikyCoefficient, (float)(45.0 / (Math.PI * h * h * h * h)));
            cmd.SetComputeFloatParam(f, ShaderIds.InvRestDensity, (float)(1.0 / fluidRestDensity));
            cmd.SetComputeFloatParam(f, ShaderIds.SolidWeight, settings.solidPressure);
            cmd.SetComputeFloatParam(f, ShaderIds.Regularization, (float)(settings.fluidRelaxation * fluidGradientSum));
            cmd.SetComputeFloatParam(f, ShaderIds.CompressionDecay, settings.fluidExpansionTime > 0f
                ? Mathf.Exp(-substepDt / settings.fluidExpansionTime)
                : 0f);
            cmd.SetComputeFloatParam(f, ShaderIds.CompressionStep, FluidExpansionRate * substepDt);
            cmd.SetComputeFloatParam(f, ShaderIds.ArtificialPressureScale,
                (float)(settings.artificialPressure / fluidGradientSum));
            cmd.SetComputeFloatParam(f, ShaderIds.InvArtificialPressureW,
                (float)(1.0 / FluidKernels.Poly6(ArtificialPressureDistance * h, h)));
            // XSPH viscosity c is given per 1/60 s; the blend of one substep compounds to it.
            float blend = 1f - Mathf.Pow(1f - settings.fluidViscosity, substepDt * 60f);
            cmd.SetComputeFloatParam(f, ShaderIds.ViscosityBlend, blend);
            cmd.SetComputeFloatParam(f, ShaderIds.Vorticity, settings.vorticityConfinement);
            cmd.SetComputeFloatParam(f, ShaderIds.SurfaceTension, settings.surfaceTension);
            cmd.SetComputeFloatParam(f, ShaderIds.Adhesion, settings.adhesion);
            cmd.SetComputeFloatParam(f, ShaderIds.SubstepDt, substepDt);
            double spacing = 2.0 * settings.particleRadius;
            cmd.SetComputeFloatParam(f, ShaderIds.RestSpacing, (float)spacing);
            cmd.SetComputeFloatParam(f, ShaderIds.BoundaryCoefficient,
                (float)FluidKernels.BoundaryLayerCoefficient(h, spacing));
            cmd.SetComputeIntParam(f, ShaderIds.ColliderCount, colliders.Count);
            cmd.SetComputeIntParam(f, ShaderIds.GroundEnabled, settings.groundPlane ? 1 : 0);
            cmd.SetComputeVectorParam(f, ShaderIds.GroundPlane, new Vector4(0f, 1f, 0f, 0f));
            cmd.SetComputeVectorParam(f, ShaderIds.Gravity, settings.gravity);
            cmd.SetComputeVectorParam(f, ShaderIds.Wind, settings.wind);
            cmd.SetComputeFloatParam(f, ShaderIds.GasBuoyancy, settings.gasBuoyancy);
            cmd.SetComputeFloatParam(f, ShaderIds.GasDrag, settings.gasDrag);
            cmd.SetComputeFloatParam(f, ShaderIds.GasTurbulence, settings.gasTurbulence);
            cmd.SetComputeFloatParam(f, ShaderIds.GasCohesion, settings.gasCohesion);
        }

        // Once per step, before the prediction: gas cools and the heaters heat it (UpdateGasTemperatures).
        void RecordGasTemperatures(CommandBuffer cmd)
        {
            ComputeShader f = fluidKernels;
            cmd.SetComputeIntParam(f, ShaderIds.ActiveCount, activeCount);
            cmd.SetComputeIntParam(f, ShaderIds.GasHeaterCount, heaters.Count);
            cmd.SetComputeFloatParam(f, ShaderIds.GasCoolingFactor, Mathf.Exp(-settings.gasCooling * settings.timeStep));
            cmd.DispatchCompute(f, updateGasTemperaturesKernel, SolverShaders.GroupCount(activeCount), 1, 1);
        }

        // Once per step, after the velocity update of its last substep (Flex Alg. 1, steps 24-25): the diffuse
        // particles move with the fluid around them (AdvectDiffuse). Without particles the grid is stale: the diffuse
        // particles then only relax towards the wind. stepIndex of stepCount places the step in the frame, for the
        // poses of the shapes.
        void RecordAdvectDiffuse(CommandBuffer cmd, bool useGrid, int stepIndex, int stepCount)
        {
            ComputeShader f = fluidKernels;
            double h = settings.FluidKernelRadius;
            cmd.SetComputeFloatParam(f, ShaderIds.KernelRadius, (float)h);
            cmd.SetComputeFloatParam(f, ShaderIds.Poly6Coefficient, (float)(315.0 / (64.0 * Math.PI * h * h * h)));
            cmd.SetComputeIntParam(f, ShaderIds.DiffuseCapacity, diffuse.Capacity);
            cmd.SetComputeFloatParam(f, ShaderIds.DiffuseDt, settings.timeStep);
            cmd.SetComputeFloatParam(f, ShaderIds.DiffuseWindDecay, Mathf.Exp(-settings.gasDrag * settings.timeStep));
            cmd.SetComputeFloatParam(f, ShaderIds.DiffuseSolidDistance, 2f * settings.particleRadius);
            cmd.SetComputeFloatParam(f, ShaderIds.DiffuseShapeDistance, settings.particleRadius);
            cmd.SetComputeIntParam(f, ShaderIds.ColliderCount, colliders.Count);
            cmd.SetComputeFloatParam(f, ShaderIds.ColliderStepStart, (float)stepIndex / stepCount);
            cmd.SetComputeFloatParam(f, ShaderIds.ColliderT1, (stepIndex + 1f) / stepCount);
            useGrid &= grid.CellSize > 0f;
            cmd.SetComputeIntParam(f, ShaderIds.DiffuseUseGrid, useGrid ? 1 : 0);
            cmd.SetComputeIntParam(f, ShaderIds.TableSize, grid.TableSize);
            cmd.SetComputeFloatParam(f, ShaderIds.InvCellSize, useGrid ? 1f / grid.CellSize : 0f);
            cmd.SetComputeVectorParam(f, ShaderIds.Wind, settings.wind);
            cmd.SetComputeIntParam(f, ShaderIds.GroundEnabled, settings.groundPlane ? 1 : 0);
            cmd.SetComputeVectorParam(f, ShaderIds.GroundPlane, new Vector4(0f, 1f, 0f, 0f));
            cmd.DispatchCompute(f, advectDiffuseKernel, SolverShaders.GroupCount(Math.Max(diffuse.Capacity, 1)), 1,
                1);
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
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.SortedSlots, grid.SortedSlots);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.SortedPositions, grid.SortedPositions);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.SortedPrevPositions, sortedPrevPositions);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.SortedStepStart, sortedStepStart);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.SortedPhases, grid.SortedPhases);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.Neighbors, grid.Neighbors);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.NeighborCounts, grid.NeighborCounts);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.ParticleSdf, shapeMatching.ParticleSdf);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.ParticleBodies, shapeMatching.ParticleBodies);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.BodyStates, shapeMatching.States);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.ContactCounts, contactCounts);
                cmd.SetComputeBufferParam(contactKernels, k, ShaderIds.BodyContacts, shapeMatching.BodyContacts);
            }
        }

        void BindColliderBuffers(CommandBuffer cmd)
        {
            foreach (int k in new[] { countShapeContactsKernel, collideShapesKernel })
            {
                cmd.SetComputeBufferParam(colliderKernels, k, ShaderIds.Positions, positions);
                cmd.SetComputeBufferParam(colliderKernels, k, ShaderIds.PrevPositions, prevPositions);
                cmd.SetComputeBufferParam(colliderKernels, k, ShaderIds.ActiveSlots, activeSlots);
                cmd.SetComputeBufferParam(colliderKernels, k, ShaderIds.Phases, phases);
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
            cmd.SetComputeBufferParam(particleKernels, kernel, ShaderIds.GasStates, gasStates);
        }

        // One step follows Flex Alg. 1 combined with Small Steps Alg. 1:
        //   collision detection once at the predicted positions (neighbour lists and contacts with a margin, reused by
        //   all substeps), then per substep: predict (and the force of Grab) → iterations × constraint groups (distance constraints:
        //   Gauss-Seidel over graph colours; volumes; density; contacts: Jacobi, averaged, SOR; colliders; ground; shape
        //   matching) → update velocities.
        // stepIndex of stepCount: the position of this step in the frame, for the motion of kinematic shapes.
        void RecordStep(CommandBuffer cmd, int stepIndex, int stepCount)
        {
            cmd.BeginSample(SolverProfiling.Step);

            // Neighbour lists are built once per step at the positions the particles would reach at its end without
            // constraints (Flex Alg. 1, PBF Alg. 1), so pairs that approach each other during the step are listed
            // however fast they move. The search radius adds a margin to the contact distance 2r for the corrections
            // of the constraints within the step (Flex §9, Small Steps §4.2). Contacts themselves are evaluated in
            // every substep. Pairs with a fluid particle are listed out to its kernel radius plus the margin.
            bool fluids = fluidCount > 0;
            bool gases = gasCount > 0 && activeCount > 0;
            bool advectDiffuse = diffuse.Capacity > 0 &&
                diffuse.MayBeAlive(stats.SimulatedTime + stepIndex * (double)settings.timeStep);
            // Foam outlives the liquid it came from.
            double stepEnd = stats.SimulatedTime + (stepIndex + 1) * (double)settings.timeStep;
            bool liquids = fluidCount > gasCount;
            bool foams = foam.Capacity > 0 && (liquids || foam.MayBeAlive(stepEnd));
            if (gases)
                RecordGasTemperatures(cmd);
            cmd.SetComputeFloatParam(particleKernels, ShaderIds.GasBuoyancy, settings.gasBuoyancy);
            cmd.BeginSample(SolverProfiling.CollisionDetection);
            if (activeCount > 0)
                RecordStepPrediction(cmd);
            // Diffuse particles and foam look up fluid within h and solids around them in the same grid, so its cells cover the
            // fluid kernel while any live; pairs without fluid are still listed at the contact radius only.
            grid.RecordBuild(cmd, predicted, phases, restPositions, activeSlots, activeCount,
                settings.ContactSearchRadius, fluids || advectDiffuse || foams ? settings.FluidSearchRadius : 0f,
                RestFilterFactor * 2f * settings.particleRadius);
            cmd.EndSample(SolverProfiling.CollisionDetection);

            if (activeCount > 0)
            {
                float h = settings.SubstepDeltaTime;
                int particleGroups = SolverShaders.GroupCount(activeCount);
                bool distance = distanceConstraints.Count > 0;
                // Fluid particles have no contacts with each other, only a density.
                bool contacts = fluidCount < activeCount;
                densityCount = fluids ? activeCount : 0;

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
                cmd.SetComputeFloatParam(contactKernels, ShaderIds.Relaxation, settings.relaxation);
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
                if (fluids)
                    SetFluidParameters(cmd, h);
                // Baroclinic turbulence needs the vortex strengths; gas cohesion has no curvature term, no normals.
                bool gasTurbulence = gases && settings.gasTurbulence > 0f;
                bool fluidNormalsOrVorticity = settings.surfaceTension > 0f || settings.vorticityConfinement > 0f ||
                    gasTurbulence;
                bool fluidForces = fluidNormalsOrVorticity || settings.fluidViscosity > 0f || settings.adhesion > 0f ||
                    (gases && (settings.gasDrag > 0f || settings.gasCohesion > 0f));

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
                    if (grab.Active)
                        grab.RecordSubstep(cmd, (substepInFrame + 1) / substepsInFrame, h);
                    cmd.SetComputeFloatParam(colliderKernels, ShaderIds.ColliderT0, substepInFrame / substepsInFrame);
                    cmd.SetComputeFloatParam(colliderKernels, ShaderIds.ColliderT1,
                        (substepInFrame + 1) / substepsInFrame);
                    if (fluids)
                    {
                        cmd.SetComputeFloatParam(fluidKernels, ShaderIds.ColliderT0, substepInFrame / substepsInFrame);
                        cmd.SetComputeFloatParam(fluidKernels, ShaderIds.ColliderT1,
                            (substepInFrame + 1) / substepsInFrame);
                    }

                    if (contacts || fluids)
                        grid.RecordGather(cmd, prevPositions, sortedPrevPositions);
                    if (substep == 0 && (contacts || advectDiffuse || foams))
                        grid.RecordGather(cmd, stepStart, sortedStepStart);

                    for (int iteration = 0; iteration < settings.iterations; iteration++)
                    {
                        // Constraint groups are applied one after another (Flex §4.3).
                        if (distance)
                            RecordDistanceConstraints(cmd, iteration, particleGroups);

                        if (volumes)
                            RecordVolumeConstraints(cmd, iteration);

                        // Density constraints of the fluid (PBF Alg. 1, lines 9-19): lambdas, then the corrections
                        // of all particles from them, applied together (Jacobi). Before the contacts, so contacts
                        // with solids, shapes and the ground have the last word.
                        if (fluids)
                        {
                            grid.RecordGather(cmd, positions, grid.SortedPositions);
                            cmd.SetComputeIntParam(fluidKernels, ShaderIds.FirstIteration, iteration == 0 ? 1 : 0);
                            cmd.DispatchCompute(fluidKernels, fluidLambdasKernel, particleGroups, 1, 1);
                            cmd.DispatchCompute(fluidKernels, fluidDeltasKernel, particleGroups, 1, 1);
                        }

                        if (contacts)
                            grid.RecordGather(cmd, positions, grid.SortedPositions);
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
                        if (contacts)
                            cmd.DispatchCompute(contactKernels, solveContactsKernel, particleGroups, 1, 1);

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

                    // For the diffuse particles, the foam, the fluid forces and the fluid surface renderer.
                    bool lastSubstep = substep == settings.substeps - 1;
                    if (fluids && (fluidForces || lastSubstep) || (advectDiffuse || foams) && lastSubstep)
                    {
                        grid.RecordGather(cmd, positions, grid.SortedPositions);
                        grid.RecordGather(cmd, velocities, sortedVelocities);
                    }

                    // Diffuse particles take the velocity of the step's end, before the fluid forces change it (Flex
                    // Alg. 1, steps 24-26).
                    if (advectDiffuse && lastSubstep)
                        RecordAdvectDiffuse(cmd, useGrid: true, stepIndex, stepCount);

                    // Velocity forces of the fluid after the velocity update (PBF Alg. 1, lines 20-22): XSPH
                    // viscosity, vorticity confinement, surface tension and adhesion (Akinci et al. 2013), and the
                    // drag and baroclinic turbulence of gas (Flex Eq. 29-32).
                    // The foam of a step needs the surface normals even without surface tension.
                    bool foamStep = foams && lastSubstep;
                    if (fluids && (fluidNormalsOrVorticity || liquids && foamStep))
                    {
                        if (gasTurbulence)
                            grid.RecordGather(cmd, gasStates, sortedGasStates);
                        cmd.DispatchCompute(fluidKernels, fluidVorticityNormalsKernel, particleGroups, 1, 1);
                    }
                    if (foamStep)
                    {
                        foam.RecordStep(cmd, settings, grid, activeCount, colliders.Count, stepIndex, stepCount,
                            liquids, stepEnd);
                    }
                    if (fluids && fluidForces)
                        cmd.DispatchCompute(fluidKernels, fluidForcesKernel, particleGroups, 1, 1);
                }
                cmd.EndSample(SolverProfiling.Substeps);
            }
            else
            {
                if (advectDiffuse)
                    RecordAdvectDiffuse(cmd, useGrid: false, stepIndex, stepCount);
                if (foams)
                {
                    foam.RecordStep(cmd, settings, grid, 0, colliders.Count, stepIndex, stepCount,
                        hasLiquid: false, stepEnd);
                }
            }

            cmd.EndSample(SolverProfiling.Step);
        }

        // PredictStep (Particles.compute): the predictions of all substeps summed up. With the substep h and the
        // velocity decay a = e^(-c h), Predict computes v_k = a v_(k-1) + h g and x_k = x_(k-1) + h v_k, so after n
        // substeps x_n = x_0 + c_v v_0 + c_g g with c_v = h Σ_(k=1..n) a^k and c_g = h² Σ_(k=1..n) Σ_(j<k) a^j.
        // Without damping c_v = Δt and c_g = Δt² (n + 1) / (2n).
        void RecordStepPrediction(CommandBuffer cmd)
        {
            float h = settings.SubstepDeltaTime;
            double decay = Math.Exp(-settings.damping * h);
            double power = 1.0, geometric = 0.0, velocitySum = 0.0, gravitySum = 0.0;
            for (int k = 1; k <= settings.substeps; k++)
            {
                geometric += power;  // Σ_(j<k) a^j
                power *= decay;      // a^k
                velocitySum += power;
                gravitySum += geometric;
            }
            cmd.SetComputeIntParam(particleKernels, ShaderIds.ActiveCount, activeCount);
            cmd.SetComputeVectorParam(particleKernels, ShaderIds.Gravity, settings.gravity);
            cmd.SetComputeFloatParam(particleKernels, ShaderIds.GasBuoyancy, settings.gasBuoyancy);
            cmd.SetComputeFloatParam(particleKernels, ShaderIds.StepDt, settings.timeStep);
            cmd.SetComputeFloatParam(particleKernels, ShaderIds.StepVelocityFactor, (float)(h * velocitySum));
            cmd.SetComputeFloatParam(particleKernels, ShaderIds.StepGravityFactor, (float)(h * h * gravitySum));
            cmd.DispatchCompute(particleKernels, predictStepKernel, SolverShaders.GroupCount(activeCount), 1, 1);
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

        // Compression of the fluid that may expand at once, per second (AllowedCompression in Fluids.compute): 3 % per
        // substep at 3 substeps of a 0.02 s step, 1 % at 10. Slower, deep water sagged; faster, water at rest did not calm
        // down with one iteration.
        const float FluidExpansionRate = 5f;

        // |dq| of the artificial pressure in kernel radii (PBF Eq. 13 suggests 0.1 h to 0.3 h).
        const double ArtificialPressureDistance = 0.2;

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
