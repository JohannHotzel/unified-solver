#ifndef UNIFIED_SOLVER_DIFFUSE_COMMON_INCLUDED
#define UNIFIED_SOLVER_DIFFUSE_COMMON_INCLUDED

// Shared by the particles without mass that the fluid carries along: smoke (AdvectDiffuse in Fluids.compute) and foam
// (Foam.compute). They look up the particles around them in the step's grid (Neighbors.compute) and stay outside of the
// collision shapes. Include after SolverCommon.hlsl and ColliderShapes.hlsl.

StructuredBuffer<float4> _SortedPositions;   // xyz position, w inverse mass, per sorted index
StructuredBuffer<float4> _SortedStepStart;   // positions at the start of the step
StructuredBuffer<uint> _CellStarts;
uint _TableSize;
float _InvCellSize;

StructuredBuffer<GpuCollider> _Colliders;
uint _ColliderCount;
float _ColliderStepStart;       // fraction of the frame at the start of the step
float _ColliderT1;              // and at the end of the substep (Colliders.compute)
float4 _GroundPlane;            // xyz normal, w offset
uint _GroundEnabled;
float _DiffuseShapeDistance;    // distance kept from shapes and the ground

// Offset of cell c of the 3 x 3 x 3 block around a cell, c in [0, 27).
int3 CellOffset(uint c)
{
    return int3(c % 3u, (c / 3u) % 3u, c / 9u) - 1;
}

// Two of the 27 cells around a cell can share a bucket of the hash table. Bit c is set if cell c is the first with its
// bucket, so a loop over the set bits visits every bucket once. Unrolled, so the hashes stay in registers.
uint DistinctBuckets(int3 cell)
{
    uint mask = 0;
    uint buckets[27];
    [unroll]
    for (uint i = 0; i < 27; i++)
    {
        buckets[i] = HashCell(cell + CellOffset(i), _TableSize - 1);
        bool repeated = false;
        [unroll]
        for (uint b = 0; b < i; b++)
            repeated = repeated || buckets[b] == buckets[i];
        mask |= repeated ? 0u : 1u << i;
    }
    return mask;
}

// Moves x out of the shapes and the ground to the distance _DiffuseShapeDistance from them. The particle was at start
// at the fraction startTime of the frame, and leaves a shape on the side it came from.
float3 KeepOutOfShapes(float3 start, float startTime, float3 x)
{
    if (_GroundEnabled != 0)
    {
        float distance = dot(_GroundPlane.xyz, x) + _GroundPlane.w;
        if (distance < _DiffuseShapeDistance)
            x += (_DiffuseShapeDistance - distance) * _GroundPlane.xyz;
    }
    for (uint k = 0; k < _ColliderCount; k++)
    {
        GpuCollider c = _Colliders[k];
        float3 position;
        float4 rotation;
        ColliderPose(c, startTime, position, rotation);
        float3 localStart = InverseRotateVector(rotation, start - position);
        ColliderPose(c, _ColliderT1, position, rotation);
        float3 local = InverseRotateVector(rotation, x - position);
        float reach = c.size.w + _DiffuseShapeDistance + length(local - localStart);
        if (c.size.w >= 0.0 && dot(local, local) > reach * reach)
            continue;
        float3 localNormal;
        float phi = SweptShapeDistance(c, localStart, local, localNormal);
        if (phi < _DiffuseShapeDistance)
            x += (_DiffuseShapeDistance - phi) * RotateVector(rotation, localNormal);
    }
    return x;
}

// Solid particles near a massless particle are kept as sorted indices in an array of this size and a count. (Not in a
// struct: the compiler cannot write to an array in a struct at a place only known at run time.)
#define MAX_NEARBY_SOLIDS 16

// How far around a particle to look for solids it can touch in this step. A particle at rest needs a margin too: gravity
// or wind can move it into a sphere that it does not touch yet. The upper bound keeps the search within the 27 cells.
float SolidReach(float distance, float3 velocity, float dt)
{
    return distance + clamp(1.5 * length(velocity) * dt, 0.5 * distance, distance);
}

// Keeps solid particle k if its way through the step comes within reach of x.
void AddSolid(inout uint solids[MAX_NEARBY_SOLIDS], inout uint count, uint k, float3 x, float reach)
{
    if (count >= MAX_NEARBY_SOLIDS)
        return;
    float3 from = _SortedStepStart[k].xyz;
    float3 path = _SortedPositions[k].xyz - from;
    float t = saturate(dot(x - from, path) / max(dot(path, path), 1e-20));
    float3 gap = x - (from + t * path);
    if (dot(gap, gap) < reach * reach)
        solids[count++] = k;
}

// Where a particle that moved from start to position in this step ends if it keeps the given distance from the solid
// particles.
//
// A sphere around a solid counts if the particle's way through the step relative to it, a straight line, came into it,
// even if the particle ends outside it: a cloth that passed the particle between its particles leaves it just outside
// the spheres on either side of its way, and leaving only some of them tilts the way out into the others. The particle
// goes back through a sphere only if it started on the side it leaves to: between two layers of a folded cloth closer
// than twice the distance there is no way out, and it stays between them instead of being pushed through one. A second
// round only pushes the particle out of spheres the first one moved it into, never through one.
float3 KeepOutOfSolids(float3 start, float3 position, uint solids[MAX_NEARBY_SOLIDS], uint count, float distance)
{
    float distanceSq = distance * distance;
    for (uint round = 0; round < 2 && count > 0; round++)
    {
        float3 direction = 0.0;  // away from those spheres at the end of the step, weighted by how deep it came
        float3 cameFrom = 0.0;   // the same at the start of the step
        uint entered = 0;        // bit s: sphere s counts
        for (uint s = 0; s < count; s++)
        {
            uint solid = solids[s];
            float3 now = position - _SortedPositions[solid].xyz;
            float3 before = start - _SortedStepStart[solid].xyz;
            float3 path = now - before;
            float t = saturate(-dot(before, path) / max(dot(path, path), 1e-20));
            float3 closest = before + t * path;
            float closestSq = dot(closest, closest);
            if (closestSq >= distanceSq || (round > 0 && dot(now, now) >= distanceSq))
                continue;
            entered |= 1u << s;
            float depth = distance - sqrt(closestSq);
            float nowSq = dot(now, now);
            float beforeSq = dot(before, before);
            if (nowSq > 1e-12 * distanceSq)
                direction += now * (depth * rsqrt(nowSq));
            if (beforeSq > 1e-12 * distanceSq)
                cameFrom += before * (depth * rsqrt(beforeSq));
        }
        float directionSq = dot(direction, direction);
        float cameFromSq = dot(cameFrom, cameFrom);
        bool hasDirection = directionSq > 1e-12 * distanceSq;
        bool hasCameFrom = cameFromSq > 1e-12 * distanceSq;
        float3 n = 0.0;
        if (hasCameFrom && (!hasDirection || dot(cameFrom, direction) < 0.5 * sqrt(cameFromSq * directionSq)))
            n = cameFrom * rsqrt(cameFromSq);
        else if (hasDirection)
            n = direction * rsqrt(directionSq);
        else
            break;
        // Along n to where the last of those spheres ends: the far root of |d + t n| = distance, where the line meets it.
        float exitDistance = 0.0;
        for (uint e = 0; e < count; e++)
        {
            if ((entered & (1u << e)) == 0)
                continue;
            uint solid = solids[e];
            float3 d = position - _SortedPositions[solid].xyz;
            float b = dot(n, d);
            if (b < 0.0 && (round > 0 || dot(n, start - _SortedStepStart[solid].xyz) <= 0.0))
                continue;
            float discriminant = b * b - (dot(d, d) - distanceSq);
            if (discriminant > 0.0)
                exitDistance = max(exitDistance, sqrt(discriminant) - b);
        }
        position += exitDistance * n;
    }
    return position;
}

#endif
