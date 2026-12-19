#ifndef UNIFIED_SOLVER_SOLVER_MESH_INCLUDED
#define UNIFIED_SOLVER_SOLVER_MESH_INCLUDED

// Shared vertex logic of all SolverMesh passes. The vertices of a cloth or rope are written into _MeshVertices by
// SolverMeshes.compute every frame; an indexed draw then reads vertex SV_VertexID from there (no vertex buffer, no
// readback).

#include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

struct MeshVertex
{
    float3 position;   // solver space
    float3 normal;
};

StructuredBuffer<MeshVertex> _MeshVertices;
StructuredBuffer<float2> _MeshUVs;
float4x4 _SolverToWorld;
float4x4 _WorldToSolver;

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
    SolverMeshVertex v;
    v.positionWS = mul(_SolverToWorld, float4(m.position, 1.0)).xyz;
    // Normals transform with the inverse transpose, so non-uniform scale of the solver keeps them perpendicular.
    v.normalWS = normalize(mul(m.normal, (float3x3)_WorldToSolver));
    v.uv = TRANSFORM_TEX(_MeshUVs[input.vertexID], _BaseMap);
    return v;
}

#endif
