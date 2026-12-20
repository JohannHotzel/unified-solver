#ifndef UNIFIED_SOLVER_SOLVER_MESH_INCLUDED
#define UNIFIED_SOLVER_SOLVER_MESH_INCLUDED

// Shared vertex logic of all SolverMesh passes. The vertices of a cloth or rope are written into _MeshVertices by
// SolverMeshes.compute every frame; an indexed draw then reads vertex SV_VertexID from there (no vertex buffer, no
// readback).
//
// With SOLVER_BODY, _MeshVertices holds a body's mesh in its rest space once, and every instance of the draw is one
// body: SV_InstanceID picks its id from _BodyIndices, and the transform from rest to solver space comes straight
// from the body states written by ShapeMatching.compute.

#include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"
#if defined(SOLVER_BODY)
#include "Bodies.hlsl"
#endif

struct MeshVertex
{
    float3 position;   // solver space
    float3 normal;
};

StructuredBuffer<MeshVertex> _MeshVertices;
StructuredBuffer<float2> _MeshUVs;
float4x4 _SolverToWorld;
float4x4 _WorldToSolver;
#if defined(SOLVER_BODY)
StructuredBuffer<float4> _BodyStates;
StructuredBuffer<uint> _BodyIndices;
#endif

CBUFFER_START(UnityPerMaterial)
    float4 _BaseMap_ST;
    half4 _BaseColor;
    half _Specular;
    half _Cull;
CBUFFER_END

TEXTURE2D(_BaseMap);
SAMPLER(sampler_BaseMap);

struct Attributes
{
    uint vertexID : SV_VertexID;
#if defined(SOLVER_BODY)
    uint instanceID : SV_InstanceID;
#endif
};

struct SolverMeshVertex
{
    float3 positionWS;
    float3 normalWS;
    float2 uv;
};

SolverMeshVertex GetSolverMeshVertex(Attributes input)
{
    MeshVertex m = _MeshVertices[input.vertexID];
#if defined(SOLVER_BODY)
    uint body = _BodyIndices[input.instanceID] * BODY_STATE_STRIDE + BODY_TRANSFORM;
    float4 row0 = _BodyStates[body];
    float4 row1 = _BodyStates[body + 1];
    float4 row2 = _BodyStates[body + 2];
    m.position = float3(dot(row0.xyz, m.position) + row0.w, dot(row1.xyz, m.position) + row1.w,
        dot(row2.xyz, m.position) + row2.w);
    // The transform may stretch (soft and plastic bodies): normals go with its cofactor matrix, the inverse
    // transpose times the positive determinant.
    m.normal = float3(dot(cross(row1.xyz, row2.xyz), m.normal), dot(cross(row2.xyz, row0.xyz), m.normal),
        dot(cross(row0.xyz, row1.xyz), m.normal));
#endif
    SolverMeshVertex v;
    v.positionWS = mul(_SolverToWorld, float4(m.position, 1.0)).xyz;
    // Normals transform with the inverse transpose, so non-uniform scale of the solver keeps them perpendicular.
    v.normalWS = normalize(mul(m.normal, (float3x3)_WorldToSolver));
    v.uv = TRANSFORM_TEX(_MeshUVs[input.vertexID], _BaseMap);
    return v;
}

#endif
