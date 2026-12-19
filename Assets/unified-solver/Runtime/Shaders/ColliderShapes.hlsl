#ifndef UNIFIED_SOLVER_COLLIDER_SHAPES_INCLUDED
#define UNIFIED_SOLVER_COLLIDER_SHAPES_INCLUDED

// Kinematic collision shapes (ColliderShapeType in C#). Every shape is described in its local frame; the pose
// (position, rotation) moves it into solver space. Distances are signed: negative inside the shape.

#define SHAPE_SPHERE 0
#define SHAPE_CAPSULE 1
#define SHAPE_BOX 2
#define SHAPE_PLANE 3
#define SHAPE_SDF 4

struct GpuCollider
{
    float4 startPosition;  // xyz pose at the start of the frame, w shape type
    float4 startRotation;  // quaternion xyzw
    float4 endPosition;    // xyz pose at the end of the frame, w SDF index
    float4 endRotation;    // on the same hemisphere as startRotation
    float4 size;           // see ColliderShapeType
    float4 friction;       // x static, y kinetic
};

struct SdfInfo
{
    float4 boundsMin;      // xyz, w cell size
    int4 resolution;       // xyz, w offset into _SdfValues
};

float3 RotateVector(float4 q, float3 v)
{
    float3 t = 2.0 * cross(q.xyz, v);
    return v + q.w * t + cross(q.xyz, t);
}

float3 InverseRotateVector(float4 q, float3 v)
{
    return RotateVector(float4(-q.xyz, q.w), v);
}

// Pose at fraction t of the frame: linear position, normalised linear quaternion (nlerp). Rotations per frame are
// small, where nlerp and slerp agree.
void ColliderPose(GpuCollider c, float t, out float3 position, out float4 rotation)
{
    position = lerp(c.startPosition.xyz, c.endPosition.xyz, t);
    rotation = normalize(lerp(c.startRotation, c.endRotation, t));
}

float SphereDistance(float3 p, float radius, out float3 normal)
{
    float len = length(p);
    normal = len > 1e-9 ? p / len : float3(0.0, 1.0, 0.0);
    return len - radius;
}

// Capsule around the local y axis: segment from -halfHeight to +halfHeight, then the radius.
float CapsuleDistance(float3 p, float radius, float halfHeight, out float3 normal)
{
    float3 q = p - float3(0.0, clamp(p.y, -halfHeight, halfHeight), 0.0);
    return SphereDistance(q, radius, normal);
}

float BoxDistance(float3 p, float3 halfExtents, out float3 normal)
{
    float3 q = abs(p) - halfExtents;
    float3 s = float3(p.x < 0.0 ? -1.0 : 1.0, p.y < 0.0 ? -1.0 : 1.0, p.z < 0.0 ? -1.0 : 1.0);
    float3 outside = max(q, 0.0);
    float outsideLength = length(outside);

    // Inside: leave through the nearest face.
    float distance = max(q.x, max(q.y, q.z));
    normal = q.x >= q.y && q.x >= q.z ? float3(s.x, 0.0, 0.0)
        : q.y >= q.z ? float3(0.0, s.y, 0.0)
        : float3(0.0, 0.0, s.z);
    if (outsideLength > 0.0)
    {
        normal = s * outside / outsideLength;
        distance = outsideLength;
    }
    return distance;
}

float PlaneDistance(float3 p, out float3 normal)
{
    normal = float3(0.0, 1.0, 0.0);
    return p.y;
}

#endif
