using System;
using UnityEngine;

namespace UnifiedSolver
{
    public enum ColliderShapeType
    {
        /// <summary>size.x: radius.</summary>
        Sphere = 0,

        /// <summary>size.x: radius, size.y: half length of the core segment along the local y axis.</summary>
        Capsule = 1,

        /// <summary>size: half extents.</summary>
        Box = 2,

        /// <summary>Infinite plane through the position with normal local +y. size is unused.</summary>
        Plane = 3,

        /// <summary>Signed distance field of <see cref="SolverColliderShape.sdf"/>, size.x: uniform scale.</summary>
        Sdf = 4,
    }

    /// <summary>
    /// A kinematic collision shape in solver space (Flex §9). Shapes push particles but receive no force. Pass the
    /// pose at the end of the frame to <see cref="SolverCore.SetColliders"/>; the solver remembers the previous pose
    /// by <see cref="id"/> and moves the shape smoothly between both during the frame, so moving and rotating shapes
    /// carry particles along through friction.
    /// </summary>
    [Serializable]
    public struct SolverColliderShape
    {
        /// <summary>Stable identity across frames. A new id starts at rest.</summary>
        public int id;

        public ColliderShapeType type;
        public Vector3 position;
        public Quaternion rotation;

        /// <summary>Meaning depends on <see cref="type"/>.</summary>
        public Vector3 size;

        /// <summary>Distance field for <see cref="ColliderShapeType.Sdf"/>.</summary>
        public SolverSdf sdf;

        public float staticFriction;
        public float dynamicFriction;

        public static SolverColliderShape Sphere(int id, Vector3 position, float radius) =>
            new() { id = id, type = ColliderShapeType.Sphere, position = position, rotation = Quaternion.identity,
                size = new Vector3(radius, 0f, 0f), staticFriction = 0.5f, dynamicFriction = 0.4f };

        public static SolverColliderShape Capsule(int id, Vector3 position, Quaternion rotation, float radius,
            float halfLength) =>
            new() { id = id, type = ColliderShapeType.Capsule, position = position, rotation = rotation,
                size = new Vector3(radius, halfLength, 0f), staticFriction = 0.5f, dynamicFriction = 0.4f };

        public static SolverColliderShape Box(int id, Vector3 position, Quaternion rotation, Vector3 halfExtents) =>
            new() { id = id, type = ColliderShapeType.Box, position = position, rotation = rotation,
                size = halfExtents, staticFriction = 0.5f, dynamicFriction = 0.4f };

        public static SolverColliderShape Plane(int id, Vector3 position, Quaternion rotation) =>
            new() { id = id, type = ColliderShapeType.Plane, position = position, rotation = rotation,
                staticFriction = 0.5f, dynamicFriction = 0.4f };

        public static SolverColliderShape FromSdf(int id, SolverSdf sdf, Vector3 position, Quaternion rotation,
            float scale = 1f) =>
            new() { id = id, type = ColliderShapeType.Sdf, position = position, rotation = rotation,
                size = new Vector3(scale, 0f, 0f), sdf = sdf, staticFriction = 0.5f, dynamicFriction = 0.4f };

        /// <summary>Radius of a sphere around the position that contains the shape; negative if unbounded.</summary>
        internal float BoundingRadius => type switch
        {
            ColliderShapeType.Sphere => size.x,
            ColliderShapeType.Capsule => size.x + size.y,
            ColliderShapeType.Box => size.magnitude,
            ColliderShapeType.Sdf => sdf != null ? size.x * sdf.BoundingRadius : 0f,
            _ => -1f,
        };

        internal void Validate()
        {
            if (!IsFinite(position) || !IsFinite(size) || !float.IsFinite(rotation.x) || !float.IsFinite(rotation.y) ||
                !float.IsFinite(rotation.z) || !float.IsFinite(rotation.w))
                throw new ArgumentException($"collider {id} has a non-finite pose or size");
            float q = rotation.x * rotation.x + rotation.y * rotation.y + rotation.z * rotation.z +
                rotation.w * rotation.w;
            if (!(q > 1e-12f))
                throw new ArgumentException($"collider {id} has a zero rotation quaternion");
            if (type == ColliderShapeType.Sdf && sdf == null)
                throw new ArgumentException($"collider {id} is an SDF shape without a distance field");
            if (type is ColliderShapeType.Sphere or ColliderShapeType.Capsule or ColliderShapeType.Sdf && !(size.x > 0f))
                throw new ArgumentException($"collider {id} needs a positive radius or scale");
            if (type == ColliderShapeType.Box && !(size.x >= 0f && size.y >= 0f && size.z >= 0f))
                throw new ArgumentException($"collider {id} has negative half extents");
            if (!(staticFriction >= 0f) || !(dynamicFriction >= 0f))
                throw new ArgumentException($"collider {id} has negative friction");
        }

        static bool IsFinite(Vector3 v) => float.IsFinite(v.x) && float.IsFinite(v.y) && float.IsFinite(v.z);
    }
}
