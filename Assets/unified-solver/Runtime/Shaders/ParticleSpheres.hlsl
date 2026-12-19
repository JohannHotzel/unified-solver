#ifndef UNIFIED_SOLVER_PARTICLE_SPHERES_INCLUDED
#define UNIFIED_SOLVER_PARTICLE_SPHERES_INCLUDED

// Shared vertex logic of all ParticleSpheres passes: one instance per active particle, read straight from the
// solver buffers (no readback). Instance i draws the particle in slot _ActiveSlots[i].

#include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

StructuredBuffer<float4> _Positions;    // xyz position in solver space, w inverse mass
StructuredBuffer<int> _Phases;
StructuredBuffer<uint> _ActiveSlots;
float4x4 _SolverToWorld;
float _ParticleRadius;

CBUFFER_START(UnityPerMaterial)
    half4 _BaseColor;
    half4 _KinematicColor;
    float _ColorByGroup;
CBUFFER_END

#define PHASE_GROUP_MASK 0x000fffff

struct Attributes
{
    float3 positionOS : POSITION;
    float3 normalOS : NORMAL;
    uint instanceID : SV_InstanceID;
};

struct SphereVertex
{
    float3 positionWS;
    float3 normalWS;
    half3 color;
};

// Distinct, stable colour per group (golden-ratio hue steps).
half3 GroupColor(int phase)
{
    float hue = frac((phase & PHASE_GROUP_MASK) * 0.61803398875 + 0.1);
    float3 rgb = saturate(abs(frac(hue + float3(0.0, 2.0 / 3.0, 1.0 / 3.0)) * 6.0 - 3.0) - 1.0);
    return half3(lerp(float3(1.0, 1.0, 1.0), rgb, 0.55));
}

SphereVertex GetSphereVertex(Attributes input)
{
    uint slot = _ActiveSlots[input.instanceID];
    float4 particle = _Positions[slot];
    float3 positionSolver = particle.xyz + input.positionOS * _ParticleRadius;

    SphereVertex v;
    v.positionWS = mul(_SolverToWorld, float4(positionSolver, 1.0)).xyz;
    v.normalWS = normalize(mul((float3x3)_SolverToWorld, input.normalOS));

    half3 color = _ColorByGroup > 0.5 ? GroupColor(_Phases[slot]) * _BaseColor.rgb : _BaseColor.rgb;
    v.color = particle.w > 0.0 ? color : _KinematicColor.rgb;
    return v;
}

#endif
