using System;
using System.Collections.Generic;
using UnityEngine;

namespace UnifiedSolver.Samples
{
    /// <summary>
    /// A rotating drum built from kinematic boxes (Flex §9): 48 wall boxes form a regular polygon around the z axis,
    /// two boxes close the ends, and the whole drum turns about z. Granular material in it is lifted on the rising
    /// side until it avalanches, so its free surface tilts; without friction it stays level. Used by the
    /// 03_Colliders sample and by its acceptance test.
    /// </summary>
    public static class RotatingDrum
    {
        public const int WallCount = 48;
        public const int ShapeCount = WallCount + 2;
        public const float WallHalfThickness = 0.1f;

        /// <summary>
        /// Writes the <see cref="ShapeCount"/> shapes of a drum turned by <paramref name="angle"/> radians about the z
        /// axis through <paramref name="center"/>. The walls' inner faces lie at <paramref name="radius"/> from the
        /// axis (the polygon's apothem), the end caps' inner faces at ±depth/2. Ids run from
        /// <paramref name="firstId"/> upwards.
        /// </summary>
        public static void Shapes(Span<SolverColliderShape> shapes, Vector3 center, float radius, float depth,
            float angle, float staticFriction, float dynamicFriction, int firstId)
        {
            if (shapes.Length < ShapeCount)
                throw new ArgumentException($"needs room for {ShapeCount} shapes", nameof(shapes));

            Quaternion spin = Quaternion.AngleAxis(angle * Mathf.Rad2Deg, Vector3.forward);
            for (int i = 0; i < WallCount; i++)
            {
                WallPose(i, radius, out Vector3 localPosition, out Quaternion localRotation);
                shapes[i] = SolverColliderShape.Box(firstId + i, center + spin * localPosition, spin * localRotation,
                    WallHalfExtents(radius, depth));
            }

            for (int side = 0; side < 2; side++)
            {
                CapPose(side, depth, out Vector3 localPosition);
                shapes[WallCount + side] = SolverColliderShape.Box(firstId + WallCount + side,
                    center + spin * localPosition, spin, CapHalfExtents(radius));
            }

            for (int i = 0; i < ShapeCount; i++)
            {
                shapes[i].staticFriction = staticFriction;
                shapes[i].dynamicFriction = dynamicFriction;
            }
        }

        /// <summary>Pose of wall <paramref name="index"/> in the drum's frame; its local +y face points at the axis.</summary>
        public static void WallPose(int index, float radius, out Vector3 position, out Quaternion rotation)
        {
            rotation = Quaternion.AngleAxis(360f * index / WallCount, Vector3.forward);
            position = rotation * new Vector3(0f, -(radius + WallHalfThickness), 0f);
        }

        /// <summary>
        /// Half extents of a wall box. The width is measured at the outer face, so neighbouring boxes overlap behind
        /// the inner corners and leave no gap.
        /// </summary>
        public static Vector3 WallHalfExtents(float radius, float depth) => new(
            (radius + 2f * WallHalfThickness) * Mathf.Tan(Mathf.PI / WallCount), WallHalfThickness,
            0.5f * depth + 2f * WallHalfThickness);

        /// <summary>Centre of end cap <paramref name="side"/> (0: -z, 1: +z) in the drum's frame.</summary>
        public static void CapPose(int side, float depth, out Vector3 position) =>
            position = new Vector3(0f, 0f, (side == 0 ? -1f : 1f) * (0.5f * depth + WallHalfThickness));

        public static Vector3 CapHalfExtents(float radius) =>
            new(radius + 2f * WallHalfThickness, radius + 2f * WallHalfThickness, WallHalfThickness);

        /// <summary>
        /// Particles on a cubic lattice (spacing 2.1 r, jitter at most 0.05 r per axis, so none overlap) filling the
        /// drum from its lowest point up to <paramref name="fillHeight"/>, at least 1.2 r away from every wall.
        /// </summary>
        public static List<Vector3> Positions(float particleRadius, Vector3 center, float radius, float depth,
            float fillHeight, int seed)
        {
            float spacing = 2.1f * particleRadius;
            float jitter = 0.05f * particleRadius;
            float clearance = 1.2f * particleRadius;
            int extent = Mathf.CeilToInt(radius / spacing);
            int extentZ = Mathf.FloorToInt((0.5f * depth - clearance) / spacing);
            var random = new System.Random(seed);
            var positions = new List<Vector3>();

            for (int iz = -extentZ; iz <= extentZ; iz++)
            for (int iy = -extent; iy <= extent; iy++)
            for (int ix = -extent; ix <= extent; ix++)
            {
                var offset = new Vector3(ix * spacing, iy * spacing, iz * spacing);
                if (new Vector2(offset.x, offset.y).magnitude > radius - clearance || offset.y > fillHeight - radius)
                    continue;
                offset += jitter * new Vector3(Jitter(random), Jitter(random), Jitter(random));
                positions.Add(center + offset);
            }

            return positions;
        }

        static float Jitter(System.Random random) => 2f * (float)random.NextDouble() - 1f;
    }
}
