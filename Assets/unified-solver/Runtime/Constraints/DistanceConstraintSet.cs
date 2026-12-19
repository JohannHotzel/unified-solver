using System;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>
    /// All distance constraints of a solver. The CPU keeps a mirror of the constraint data and uploads it when it
    /// changed; the GPU additionally stores one Lagrange multiplier per constraint (XPBD Alg. 1). Removed
    /// constraints leave a hole that the next <see cref="Add"/> reuses.
    /// </summary>
    sealed class DistanceConstraintSet : IDisposable
    {
        const int MinBufferCapacity = 64;

        readonly int particleCapacity;
        DistanceConstraint[] constraints = new DistanceConstraint[MinBufferCapacity];
        int[] freeIds = new int[MinBufferCapacity];
        int freeCount;
        int highWaterMark;
        bool dirty;

        public DistanceConstraintSet(int particleCapacity)
        {
            this.particleCapacity = particleCapacity;
        }

        /// <summary>Number of live constraints.</summary>
        public int Count => highWaterMark - freeCount;

        /// <summary>Number of entries the solve kernel has to visit, including holes.</summary>
        public int HighWaterMark => highWaterMark;

        public GraphicsBuffer ConstraintBuffer { get; private set; }

        public GraphicsBuffer LambdaBuffer { get; private set; }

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
                        Array.Resize(ref constraints, constraints.Length * 2);
                    id = highWaterMark++;
                }

                constraints[id] = source[i];
                ids[i] = id;
            }

            dirty |= source.Length > 0;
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
                constraints[ids[i]] = new DistanceConstraint(-1, -1, 0f);
                freeIds[freeCount++] = ids[i];
            }

            dirty |= ids.Length > 0;
        }

        public DistanceConstraint Get(int id)
        {
            if ((uint)id >= (uint)highWaterMark || constraints[id].particleA < 0)
                throw new ArgumentOutOfRangeException(nameof(id), id, "constraint does not exist");
            return constraints[id];
        }

        /// <summary>Records the upload of changed constraint data. Returns true if commands were recorded.</summary>
        public bool RecordUpload(CommandBuffer cmd)
        {
            if (!dirty)
                return false;
            dirty = false;

            if (ConstraintBuffer == null || ConstraintBuffer.count < highWaterMark)
            {
                int capacity = Mathf.Max(MinBufferCapacity, Mathf.NextPowerOfTwo(highWaterMark));
                ConstraintBuffer?.Release();
                LambdaBuffer?.Release();
                ConstraintBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, capacity,
                    DistanceConstraint.Stride) { name = "UnifiedSolver.DistanceConstraints" };
                LambdaBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, capacity, sizeof(float))
                    { name = "UnifiedSolver.DistanceLambdas" };
            }

            if (highWaterMark > 0)
                cmd.SetBufferData(ConstraintBuffer, constraints, 0, 0, highWaterMark);
            return true;
        }

        public void Dispose()
        {
            ConstraintBuffer?.Release();
            LambdaBuffer?.Release();
            ConstraintBuffer = null;
            LambdaBuffer = null;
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
        }
    }
}
