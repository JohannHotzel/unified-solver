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

// Signed distance fields of mesh colliders (ColliderSet). Bound by the kernels that evaluate shapes.
StructuredBuffer<SdfInfo> _SdfInfos;
StructuredBuffer<float> _SdfValues;

float SdfValue(SdfInfo info, int3 cell)
{
    int3 res = info.resolution.xyz;
    return _SdfValues[info.resolution.w + (cell.z * res.y + cell.y) * res.x + cell.x];
}

// Trilinear interpolation of the samples at boundsMin + index * cellSize. Outside the grid the distance to the
// grid is added, which is enough to reject points that are far away.
float SampleSdf(SdfInfo info, float3 p)
{
    float cellSize = info.boundsMin.w;
    float3 g = (p - info.boundsMin.xyz) / cellSize;
    float3 gClamped = clamp(g, 0.0, float3(info.resolution.xyz - 1));
    int3 i = min(int3(floor(gClamped)), info.resolution.xyz - 2);
    float3 f = gClamped - float3(i);

    float c00 = lerp(SdfValue(info, i), SdfValue(info, i + int3(1, 0, 0)), f.x);
    float c10 = lerp(SdfValue(info, i + int3(0, 1, 0)), SdfValue(info, i + int3(1, 1, 0)), f.x);
    float c01 = lerp(SdfValue(info, i + int3(0, 0, 1)), SdfValue(info, i + int3(1, 0, 1)), f.x);
    float c11 = lerp(SdfValue(info, i + int3(0, 1, 1)), SdfValue(info, i + int3(1, 1, 1)), f.x);
    float value = lerp(lerp(c00, c10, f.y), lerp(c01, c11, f.y), f.z);
    return value + length(g - gClamped) * cellSize;
}

float SdfDistance(SdfInfo info, float3 p, out float3 normal)
{
    float h = 0.5 * info.boundsMin.w;
    float3 gradient = float3(
        SampleSdf(info, p + float3(h, 0.0, 0.0)) - SampleSdf(info, p - float3(h, 0.0, 0.0)),
        SampleSdf(info, p + float3(0.0, h, 0.0)) - SampleSdf(info, p - float3(0.0, h, 0.0)),
        SampleSdf(info, p + float3(0.0, 0.0, h)) - SampleSdf(info, p - float3(0.0, 0.0, h)));
    float len = length(gradient);
    normal = len > 1e-12 ? gradient / len : float3(0.0, 1.0, 0.0);
    return SampleSdf(info, p);
}

// Signed distance of p, given in the shape's local frame, from the surface of shape c, and the outward normal there
// (also in the local frame).
float ShapeDistance(GpuCollider c, float3 p, out float3 normal)
{
    int type = (int)c.startPosition.w;
    float distance;
    if (type == SHAPE_SPHERE)
        distance = SphereDistance(p, c.size.x, normal);
    else if (type == SHAPE_CAPSULE)
        distance = CapsuleDistance(p, c.size.x, c.size.y, normal);
    else if (type == SHAPE_BOX)
        distance = BoxDistance(p, c.size.xyz, normal);
    else if (type == SHAPE_PLANE)
        distance = PlaneDistance(p, normal);
    else
    {
        // SDF with a uniform scale in size.x.
        float scale = c.size.x;
        distance = SdfDistance(_SdfInfos[(int)c.endPosition.w], p / scale, normal) * scale;
    }
    return distance;
}

// The same for a point that moved from `from` to `to`, both in the shape's local frame at their time. If it went into
// the shape on the way, the distance is that from the plane it came in through. The nearest face would be the wrong
// one once the point is deep enough inside: a wall that ends at the ground would push it down and out below, and one
// thinner than the way of a substep would let it out at the back. A point that started inside keeps the direction of
// its start.
//
// Distances grow at most as fast as the way, so only a point with start + end distance <= way can have been inside.
// The entry is found by steps that cannot pass it: to the plane at the nearest point of a convex shape, by the
// distance itself in a distance field.
float SweptShapeDistance(GpuCollider c, float3 from, float3 to, out float3 normal)
{
    float distance = ShapeDistance(c, to, normal);
    float way = length(to - from);
    if (distance < way)
    {
        float3 faceNormal;
        float face = ShapeDistance(c, from, faceNormal);
        if (face < 0.0)
        {
            if (distance < 0.0)
            {
                normal = faceNormal;
                distance = face + dot(to - from, normal);
            }
        }
        else if (face + distance <= way)
        {
            bool convex = (int)c.startPosition.w != SHAPE_SDF;
            float3 direction = (to - from) / way;
            float tolerance = 1e-3 * way;
            float gone = 0.0;
            for (int i = 0; i < 16 && face > tolerance && gone < way; i++)
            {
                float approach = convex ? -dot(direction, faceNormal) : 1.0;
                gone = approach > 1e-6 ? gone + face / approach : way;
                if (gone < way)
                    face = ShapeDistance(c, from + gone * direction, faceNormal);
            }
            if (gone < way && face <= tolerance)
            {
                normal = faceNormal;
                distance = face + (way - gone) * dot(direction, normal);
            }
        }
    }
    return distance;
}

#endif
