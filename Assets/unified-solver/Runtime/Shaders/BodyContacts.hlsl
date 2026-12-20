#ifndef UNIFIED_SOLVER_BODY_CONTACTS_INCLUDED
#define UNIFIED_SOLVER_BODY_CONTACTS_INCLUDED

// Contacts of particles that may belong to shape-matched bodies, see BodyInverseMass in Bodies.hlsl. The including
// shader declares, before including this file:
//     StructuredBuffer<int> _ParticleBodies;    // body id + 1, 0 for plain particles
//     StructuredBuffer<float4> _BodyStates;     // BODY_STATE_STRIDE float4 per body (RW in ShapeMatching)
//     ...<uint> _BodyContacts;                  // 2 per body: contacting particles and world contacts of this
//                                               // iteration, counted before the solve

#include "Bodies.hlsl"

bool IsBodyParticle(uint slot)
{
    return _ParticleBodies[slot] != 0;
}

#define BODY_PARTICLE_CONTACTS 0    // _BodyContacts[2 body + 0]: particles of the body touching other particles
#define BODY_WORLD_CONTACTS 1       // _BodyContacts[2 body + 1]: contacts of its particles with shapes and ground

// Inverse mass that a contact along the unit direction u meets at the particle in slot (position x, inverse mass
// w), split among the body's contacts of the given kind (BODY_PARTICLE_CONTACTS or BODY_WORLD_CONTACTS). Plain
// particles: w.
float ContactInverseMass(uint slot, float3 x, float w, float3 u, uint kind)
{
    // No early return: Metal then warns of an uninitialised result.
    int body = _ParticleBodies[slot] - 1;
    float inverseMass = w;
    if (body >= 0)
    {
        uint base = (uint)body * BODY_STATE_STRIDE;
        float3 arm = x - _BodyStates[base + BODY_CENTER].xyz;
        inverseMass = BodyInverseMass(_BodyStates[base + BODY_INERTIA], _BodyStates[base + BODY_INERTIA_OFF], arm,
            u, w, max(_BodyContacts[2 * body + kind], 1u));
    }
    return inverseMass;
}

// Adds contacts of a body particle to its body's count of the given kind.
void CountBodyContacts(uint slot, uint kind, uint contacts)
{
    int body = _ParticleBodies[slot] - 1;
    if (body >= 0 && contacts > 0)
        InterlockedAdd(_BodyContacts[2 * body + kind], contacts);
}

#endif
