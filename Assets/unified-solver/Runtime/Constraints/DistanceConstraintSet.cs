using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>
    /// All distance constraints of a solver. The CPU keeps a mirror of the constraint data and uploads it when it
    /// changed; the GPU additionally stores one Lagrange multiplier per constraint (XPBD Alg. 1). Removed
    /// constraints leave a hole that the next <see cref="Add"/> reuses.
    /// <para>
    /// Breaking happens on the GPU, so the constraint stops acting in the substep it breaks: the kernel stores the
    /// constraint's generation in the broken-state buffer and appends (id, generation) to a list that is read back
    /// asynchronously. The CPU then removes the constraint from its mirror. Until then a re-upload cannot revive it,
    /// because the broken state is never uploaded; a reused id gets a new generation, which the old state no longer
    /// matches.
    /// </para>
    /// <para>
    /// The upload also colours the constraints for the Gauss-Seidel sweep of the solve kernel (PBD tutorial
    /// Sec. 6.1.1): greedily in id order, each constraint takes the lowest colour not used by another constraint on
    /// one of its dynamic particles. Kinematic particles are never moved, so they do not conflict; their state comes
    /// from <see cref="SolverCore"/>, which marks the colouring dirty when a particle becomes kinematic or dynamic.
    /// Constraints that find no colour below <see cref="MaxColors"/> are solved with Jacobi afterwards.
    /// </para>
    /// </summary>
    sealed class DistanceConstraintSet : IDisposable
    {
        const int MinBufferCapacity = 64;

        /// <summary>Breaks recorded per frame. More are still broken on the GPU but removed on the CPU only later.</summary>
        public const int BrokenListCapacity = 4096;

        /// <summary>Colours of the Gauss-Seidel sweep, one dispatch each; the rest is solved with Jacobi.</summary>
        public const int MaxColors = 32;

        readonly int particleCapacity;
        DistanceConstraint[] constraints = new DistanceConstraint[MinBufferCapacity];
        int[] generations = new int[MinBufferCapacity];
        int[] freeIds = new int[MinBufferCapacity];
        int freeCount;
        int highWaterMark;
        int breakableCount;
        bool dirty;
        bool coloringDirty;

        int[] order = new int[MinBufferCapacity];
        readonly uint[] usedColors;
        readonly int[] colorStarts = new int[MaxColors + 1];
        readonly int[] colorCounts = new int[MaxColors + 1];
        int[] colorOf = new int[MinBufferCapacity];

        readonly Queue<AsyncGPUReadbackRequest> pendingReadbacks = new();
        readonly List<int> brokenScratch = new();
        static readonly uint[] Zero = { 0u };

        public DistanceConstraintSet(int particleCapacity)
        {
            this.particleCapacity = particleCapacity;
            usedColors = new uint[particleCapacity];
            // [0] count, then (id, generation) pairs.
            BrokenList = new GraphicsBuffer(GraphicsBuffer.Target.Structured, 1 + 2 * BrokenListCapacity,
                sizeof(uint)) { name = "UnifiedSolver.BrokenDistanceConstraints" };
            BrokenList.SetData(new uint[1 + 2 * BrokenListCapacity]);
            BreakGroups = new GraphicsBuffer(GraphicsBuffer.Target.Structured, particleCapacity + 1, sizeof(uint))
                { name = "UnifiedSolver.BreakGroups" };
            BreakGroups.SetData(new uint[particleCapacity + 1]);
        }

        /// <summary>Number of live constraints.</summary>
        public int Count => highWaterMark - freeCount;

        /// <summary>Number of entries the solve kernel has to visit, including holes.</summary>
        public int HighWaterMark => highWaterMark;

        public bool HasBreakable => breakableCount > 0;

        public GraphicsBuffer ConstraintBuffer { get; private set; }

        public GraphicsBuffer LambdaBuffer { get; private set; }

        /// <summary>Per constraint: the generation it broke in, 0 while intact.</summary>
        public GraphicsBuffer BrokenStateBuffer { get; private set; }

        public GraphicsBuffer BrokenList { get; }

        /// <summary>Per break group: 1 + the solver's substep counter at its last break, 0 if it never broke.</summary>
        public GraphicsBuffer BreakGroups { get; }

        /// <summary>Live constraint ids, colour by colour, then the Jacobi rest.</summary>
        public GraphicsBuffer OrderBuffer { get; private set; }

        /// <summary>Number of colours in use.</summary>
        public int ColorCount { get; private set; }

        /// <summary>Constraints that are solved with Jacobi, at the end of the order buffer.</summary>
        public int JacobiCount => colorCounts[MaxColors];

        /// <summary>Start of the Jacobi constraints in the order buffer.</summary>
        public int JacobiStart => colorStarts[MaxColors];

        /// <summary>Start and length of colour <paramref name="color"/> in the order buffer.</summary>
        public (int start, int count) ColorRange(int color) => (colorStarts[color], colorCounts[color]);

        /// <summary>The colouring has to be redone, for example because a particle became kinematic.</summary>
        public void MarkColoringDirty() => coloringDirty = true;

        /// <summary>
        /// Groups the particles that are joined by constraints: returns a representative slot per particle slot, equal
        /// for two particles if a chain of constraints between dynamic particles connects them. A particle without
        /// constraints, and every kinematic one, represents itself.
        /// </summary>
        public int[] ConnectedComponents(bool[] kinematic)
        {
            var root = new int[particleCapacity];
            for (int i = 0; i < root.Length; i++)
                root[i] = i;
            for (int i = 0; i < highWaterMark; i++)
            {
                int a = constraints[i].particleA;
                int b = constraints[i].particleB;
                if (a < 0 || kinematic[a] || kinematic[b])
                    continue;
                a = Find(root, a);
                b = Find(root, b);
                if (a != b)
                    root[b] = a;
            }
            for (int i = 0; i < root.Length; i++)
                root[i] = Find(root, i);
            return root;
        }

        static int Find(int[] root, int i)
        {
            while (root[i] != i)
            {
                root[i] = root[root[i]];
                i = root[i];
            }
            return i;
        }

        /// <summary>Raised on the CPU once broken constraints have been read back and removed.</summary>
        public event Action<IReadOnlyList<int>> Broken;

        public void Add(ReadOnlySpan<DistanceConstraint> source, Span<int> ids)
        {
            if (ids.Length != source.Length)
                throw new ArgumentException("ids must have one entry per constraint", nameof(ids));
            for (int i = 0; i < source.Length; i++)
                Validate(source[i]);

            for (int i = 0; i < source.Length; i++)
            {
                int id;
                if (freeCount > 0)
                {
                    id = freeIds[--freeCount];
                }
                else
                {
                    if (highWaterMark == constraints.Length)
                    {
                        Array.Resize(ref constraints, constraints.Length * 2);
                        Array.Resize(ref generations, constraints.Length);
                    }
                    id = highWaterMark++;
                }

                DistanceConstraint c = source[i];
                c.generation = ++generations[id];
                constraints[id] = c;
                ids[i] = id;
                if (c.breakForce > 0f)
                    breakableCount++;
            }

            dirty |= source.Length > 0;
            coloringDirty |= source.Length > 0;
        }

        public void Remove(ReadOnlySpan<int> ids)
        {
            // Mark by encoding particleA as -1 - particleA (always negative, reversible). A marked or missing id is
            // an error; undo the marks so a bad call leaves the set unchanged.
            for (int i = 0; i < ids.Length; i++)
            {
                int id = ids[i];
                if ((uint)id >= (uint)highWaterMark || constraints[id].particleA < 0)
                {
                    for (int j = 0; j < i; j++)
                        constraints[ids[j]].particleA = -1 - constraints[ids[j]].particleA;
                    throw new ArgumentException($"constraint {id} does not exist or is listed twice", nameof(ids));
                }
                constraints[id].particleA = -1 - constraints[id].particleA;
            }

            if (freeIds.Length < freeCount + ids.Length)
                Array.Resize(ref freeIds, Math.Max(freeIds.Length * 2, freeCount + ids.Length));

            for (int i = 0; i < ids.Length; i++)
            {
                if (constraints[ids[i]].breakForce > 0f)
                    breakableCount--;
                constraints[ids[i]] = new DistanceConstraint(-1, -1, 0f);
                freeIds[freeCount++] = ids[i];
            }

            dirty |= ids.Length > 0;
            coloringDirty |= ids.Length > 0;
        }

        public bool Contains(int id) => (uint)id < (uint)highWaterMark && constraints[id].particleA >= 0;

        public DistanceConstraint Get(int id)
        {
            if (!Contains(id))
                throw new ArgumentOutOfRangeException(nameof(id), id, "constraint does not exist");
            DistanceConstraint c = constraints[id];
            c.generation = 0;
            return c;
        }

        /// <summary>
        /// Records the upload of changed constraint data and colouring. <paramref name="kinematic"/> tells per
        /// particle slot whether its inverse mass is 0. Returns true if commands were recorded.
        /// </summary>
        public bool RecordUpload(CommandBuffer cmd, bool[] kinematic)
        {
            if (!dirty && !coloringDirty)
                return false;
            bool constraintsChanged = dirty;
            dirty = false;

            if (ConstraintBuffer == null || ConstraintBuffer.count < highWaterMark)
            {
                // Breaks not yet read back are lost with the old state buffer; such a constraint acts again until
                // it breaks once more.
                int capacity = Mathf.Max(MinBufferCapacity, Mathf.NextPowerOfTwo(highWaterMark));
                ConstraintBuffer?.Release();
                LambdaBuffer?.Release();
                BrokenStateBuffer?.Release();
                ConstraintBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, capacity,
                    DistanceConstraint.Stride) { name = "UnifiedSolver.DistanceConstraints" };
                LambdaBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, capacity, 4 * sizeof(float))
                    { name = "UnifiedSolver.DistanceLambdas" };
                cmd.SetBufferData(LambdaBuffer, new Vector4[capacity]);
                BrokenStateBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, capacity, sizeof(int))
                    { name = "UnifiedSolver.DistanceBrokenStates" };
                cmd.SetBufferData(BrokenStateBuffer, new int[capacity]);
                OrderBuffer?.Release();
                OrderBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, capacity, sizeof(int))
                    { name = "UnifiedSolver.DistanceConstraintOrder" };
                coloringDirty = true;
            }

            if (constraintsChanged && highWaterMark > 0)
                cmd.SetBufferData(ConstraintBuffer, constraints, 0, 0, highWaterMark);

            if (coloringDirty)
            {
                coloringDirty = false;
                int live = Color(kinematic);
                if (live > 0)
                    cmd.SetBufferData(OrderBuffer, order, 0, 0, live);
            }
            return true;
        }

        // Greedy colouring in id order (ClothInstance adds stretch constraints first, so they get the low colours).
        // Fills the order array and the colour ranges; returns the number of live constraints.
        int Color(bool[] kinematic)
        {
            Array.Clear(usedColors, 0, usedColors.Length);
            Array.Clear(colorCounts, 0, colorCounts.Length);
            if (colorOf.Length < highWaterMark)
                colorOf = new int[constraints.Length];
            if (order.Length < constraints.Length)
                order = new int[constraints.Length];

            for (int id = 0; id < highWaterMark; id++)
            {
                DistanceConstraint c = constraints[id];
                if (c.particleA < 0)
                {
                    colorOf[id] = -1;
                    continue;
                }

                bool dynamicA = !kinematic[c.particleA];
                bool dynamicB = !kinematic[c.particleB];
                uint used = (dynamicA ? usedColors[c.particleA] : 0u) | (dynamicB ? usedColors[c.particleB] : 0u);
                int color = LowestClearBit(used);
                if (color < MaxColors)
                {
                    uint bit = 1u << color;
                    if (dynamicA)
                        usedColors[c.particleA] |= bit;
                    if (dynamicB)
                        usedColors[c.particleB] |= bit;
                }
                colorOf[id] = color;
                colorCounts[color]++;
            }

            int start = 0;
            ColorCount = 0;
            for (int color = 0; color <= MaxColors; color++)
            {
                colorStarts[color] = start;
                start += colorCounts[color];
                if (color < MaxColors && colorCounts[color] > 0)
                    ColorCount = color + 1;
            }

            Span<int> next = stackalloc int[MaxColors + 1];
            colorStarts.CopyTo(next);
            for (int id = 0; id < highWaterMark; id++)
            {
                if (colorOf[id] >= 0)
                    order[next[colorOf[id]]++] = id;
            }
            return start;
        }

        // Index of the lowest zero bit, MaxColors if all are set.
        static int LowestClearBit(uint used)
        {
            uint free = ~used;
            if (free == 0u)
                return MaxColors;
            int index = 0;
            while ((free & 1u) == 0u)
            {
                free >>= 1;
                index++;
            }
            return index;
        }

        /// <summary>Clears the list of breaks before the steps of a frame.</summary>
        public void RecordClearBrokenList(CommandBuffer cmd) => cmd.SetBufferData(BrokenList, Zero, 0, 0, 1);

        /// <summary>Queues the read back of the breaks of this frame. Call after the command buffer was executed.</summary>
        public void RequestBrokenReadback() => pendingReadbacks.Enqueue(AsyncGPUReadback.Request(BrokenList));

        /// <summary>
        /// Removes the constraints reported broken by finished read backs, oldest first, and raises
        /// <see cref="Broken"/>. With <paramref name="wait"/> it blocks until all requests have finished.
        /// </summary>
        public void ProcessBrokenReadbacks(bool wait)
        {
            while (pendingReadbacks.Count > 0)
            {
                AsyncGPUReadbackRequest request = pendingReadbacks.Peek();
                if (wait)
                    request.WaitForCompletion();
                if (!request.done)
                    return;
                pendingReadbacks.Dequeue();
                if (request.hasError)
                    continue;

                var data = request.GetData<uint>();
                int count = (int)Math.Min(data[0], BrokenListCapacity);
                brokenScratch.Clear();
                for (int i = 0; i < count; i++)
                {
                    int id = (int)data[1 + 2 * i];
                    int generation = (int)data[2 + 2 * i];
                    // Skip constraints that were removed (or removed and replaced) in the meantime.
                    if (Contains(id) && constraints[id].generation == generation)
                        brokenScratch.Add(id);
                }

                if (brokenScratch.Count == 0)
                    continue;
                Remove(brokenScratch.ToArray());
                Broken?.Invoke(brokenScratch);
            }
        }

        public void Dispose()
        {
            while (pendingReadbacks.Count > 0)
                pendingReadbacks.Dequeue().WaitForCompletion();
            ConstraintBuffer?.Release();
            LambdaBuffer?.Release();
            BrokenStateBuffer?.Release();
            OrderBuffer?.Release();
            BrokenList.Release();
            BreakGroups.Release();
            OrderBuffer = null;
            ConstraintBuffer = null;
            LambdaBuffer = null;
            BrokenStateBuffer = null;
        }

        void Validate(in DistanceConstraint c)
        {
            if ((uint)c.particleA >= (uint)particleCapacity || (uint)c.particleB >= (uint)particleCapacity)
                throw new ArgumentOutOfRangeException(nameof(c), $"particle index out of range [0, {particleCapacity})");
            if (c.particleA == c.particleB)
                throw new ArgumentException("a distance constraint needs two different particles");
            if (!(c.restLength >= 0f) || float.IsInfinity(c.restLength))
                throw new ArgumentOutOfRangeException(nameof(c), c.restLength, "rest length must be finite and >= 0");
            if (!(c.compliance >= 0f) || float.IsInfinity(c.compliance))
                throw new ArgumentOutOfRangeException(nameof(c), c.compliance, "compliance must be finite and >= 0");
            if (!(c.damping >= 0f) || float.IsInfinity(c.damping))
                throw new ArgumentOutOfRangeException(nameof(c), c.damping, "damping must be finite and >= 0");
            if (!(c.breakForce >= 0f) || float.IsInfinity(c.breakForce))
                throw new ArgumentOutOfRangeException(nameof(c), c.breakForce, "break force must be finite and >= 0");
            if ((c.flags & ~(DistanceConstraintFlags.Tether | DistanceConstraintFlags.Strut)) != 0 ||
                c.flags == (DistanceConstraintFlags.Tether | DistanceConstraintFlags.Strut))
                throw new ArgumentException($"invalid flags {c.flags}", nameof(c));
            if ((uint)c.breakGroup > (uint)particleCapacity)
                throw new ArgumentOutOfRangeException(nameof(c), c.breakGroup,
                    $"break group must be 0 or 1 + a particle slot, at most {particleCapacity}");
        }
    }
}
