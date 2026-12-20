#ifndef UNIFIED_SOLVER_BODIES_INCLUDED
#define UNIFIED_SOLVER_BODIES_INCLUDED

// State of a shape-matched body, written by ShapeMatching.compute and read by the contacts (rotation of the particle
// distance gradients, inverse mass and inertia) and the body renderer (transform). Mirrors
// ShapeMatchingSet.StateStride: BODY_STATE_STRIDE float4 per body id.
#define BODY_STATE_STRIDE 12
#define BODY_ROTATION 0     // unit quaternion of the best-fitting rotation R
#define BODY_CENTER 1       // xyz centre of mass c
#define BODY_PLASTIC 2      // 3 rows: permanent deformation Sp of the rest shape (Tutorial 5.11.5)
#define BODY_TRANSFORM 5    // 3 rows of the affine map from rest space to solver space
#define BODY_ROUNDING 8     // xyz: mean rounding error of the last shape matching update, see ShapeMatch
#define BODY_TORQUE 9       // xyz: torque of the rounding errors of the last shape matching update
#define BODY_INERTIA 10     // xyz: diagonal of the inverse inertia I^-1 in solver space; w: inverse mass 1 / M
#define BODY_INERTIA_OFF 11 // xyz: I^-1 xy, xz, yz; w: stiffness s of the shape matching update (1: rigid)

float3 QuatRotate(float4 q, float3 v)
{
    float3 t = 2.0 * cross(q.xyz, v);
    return v + q.w * t + cross(q.xyz, t);
}

// Inverse mass that a contact acting on one particle of a body meets along the unit direction u.
//
// A contact moves a single particle, and shape matching then spreads that over the whole body: of a displacement
// d of particle i alone, the rigid fit keeps m_i g d at i along u, with
//     g = 1 / M + (a x u)^T I^-1 (a x u),
// a = x_i - c the arm and I the inertia of the point masses (translation m_i d / M, rotation I^-1 (a x m_i d)).
// g is the inverse mass of a rigid body at a point, as impulse-based rigid body solvers use it. Taken for a free
// particle instead, a body of 40 particles gave way about 40 times too easily: rings falling onto each other at
// 2 m/s sank in by half a particle in one step although every contact was found, and loaded bodies sank into the
// ground. A contact therefore pushes with the impulse lambda that the generalized inverse mass gives and moves
// the particle by w_i lambda, which the fit turns into the motion g lambda of a rigid body. A soft body keeps the
// fraction 1 - s of each correction where it was applied (s: stiffness of its shape matching update), so it meets
// (1 - s) w_i + s g.
//
// Contacts are solved in parallel. Each one sees the body as if it carried only its share (mass splitting, Tonge
// et al. 2012, which Flex §4.2 names beside constraint averaging): the rigid part is multiplied by the number of
// the body's particles in contact, so several contacts on one body do not add up to more than one correction.
// Contacts of one particle are averaged among themselves (Contacts.compute). Contacts with shapes and the ground
// are solved after the particle contacts, one group after the other (Flex §4.3), and split only among themselves:
// counted together with the particle contacts, a ring inside a pile met the ground with a fraction of its weight
// and sank into it.
float BodyInverseMass(float4 inertia, float4 inertiaOff, float3 arm, float3 u, float particleInverseMass,
    uint bodyContacts)
{
    float3 t = cross(arm, u);
    float3 it = float3(
        inertia.x * t.x + inertiaOff.x * t.y + inertiaOff.y * t.z,
        inertiaOff.x * t.x + inertia.y * t.y + inertiaOff.z * t.z,
        inertiaOff.y * t.x + inertiaOff.z * t.y + inertia.z * t.z);
    float rigid = inertia.w + dot(t, it);
    float s = inertiaOff.w;
    return (1.0 - s) * particleInverseMass + s * bodyContacts * rigid;
}

#endif
