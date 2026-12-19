#ifndef UNIFIED_SOLVER_COMMON_INCLUDED
#define UNIFIED_SOLVER_COMMON_INCLUDED

#define THREAD_GROUP_SIZE 64

// Mirrors UnifiedSolver.ParticleState (32 bytes).
struct ParticleState
{
    float3 position;
    float inverseMass;
    float3 velocity;
    int phase;
};

// Mirrors UnifiedSolver.DistanceConstraint (20 bytes). particleA < 0 marks a removed constraint.
struct DistanceConstraint
{
    int particleA;
    int particleB;
    float restLength;
    float compliance;
    float damping;
};

// Constraints that scatter position deltas accumulate them with integer atomics in fixed point (Flex Alg. 2/3;
// Metal has no float atomics). Integer addition is order independent, so the result is deterministic.
// 2^24 steps per metre resolve 6e-8 m, about the float32 spacing of positions near 1 m. Each contribution is
// clamped to +-DELTA_MAX metres, so fewer than 64 contributions per particle cannot overflow int32 (2^31 / 2^24 = 128).
#define DELTA_SCALE 16777216.0
#define DELTA_MAX 2.0

// Each particle owns DELTA_STRIDE ints: x, y, z and the number of contributions (n_i in Flex Eq. 12).
#define DELTA_STRIDE 4

int3 EncodeDelta(float3 delta)
{
    return int3(round(clamp(delta, -DELTA_MAX, DELTA_MAX) * DELTA_SCALE));
}

float3 DecodeDelta(int3 delta)
{
    return float3(delta) * (1.0 / DELTA_SCALE);
}

#endif
