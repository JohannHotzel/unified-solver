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
    half4 _FluidColor;
    float _ColorByGroup;
    float _ParticleFilter;  // 0 all, 1 fluid only, 2 all but fluid (ParticleRenderer.Filter)
CBUFFER_END

#define PHASE_GROUP_MASK 0x000fffff
#define PHASE_FLUID (1 << 21)
#define PHASE_HIDDEN (1 << 22)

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
    int phase = _Phases[slot];
    bool fluid = (phase & PHASE_FLUID) != 0;
    // Hidden and filtered particles collapse to a point: all their triangles are degenerate and produce no
    // fragments.
    bool hidden = (phase & PHASE_HIDDEN) != 0 || (_ParticleFilter == 1.0 && !fluid) || (_ParticleFilter == 2.0 && fluid);
    float radius = hidden ? 0.0 : _ParticleRadius;
    float3 positionSolver = particle.xyz + input.positionOS * radius;

    SphereVertex v;
    v.positionWS = mul(_SolverToWorld, float4(positionSolver, 1.0)).xyz;
    // No normal either: the shadow bias moves vertices along it, which would open the point up to a small sphere that
    // casts a shadow.
    v.normalWS = hidden ? 0.0 : normalize(mul((float3x3)_SolverToWorld, input.normalOS));

    half3 baseColor = fluid ? _FluidColor.rgb : _BaseColor.rgb;
    half3 color = _ColorByGroup > 0.5 ? GroupColor(phase) * baseColor : baseColor;
    v.color = particle.w > 0.0 ? color : _KinematicColor.rgb;
    return v;
}

#endif
