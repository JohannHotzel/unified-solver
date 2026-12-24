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

// Mirrors UnifiedSolver.DistanceConstraint (32 bytes). particleA < 0 marks a removed constraint.
struct DistanceConstraint
{
    int particleA;
    int particleB;
    float restLength;
    float compliance;
    float damping;
    float breakForce;   // N, 0: unbreakable
    int flags;          // DISTANCE_* below
    int breakGroup;     // 0 or 1 + a particle slot: constraints of a group break one at a time
    int generation;     // changes when the id is reused, see DistanceConstraintSet
};

#define DISTANCE_TETHER 1
#define DISTANCE_STRUT 2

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

// Phase bits, mirrors UnifiedSolver.ParticlePhase. Particles collide if they belong to different groups, or to the
// same group and both have the self-collide flag (Flex §3).
#define PHASE_GROUP_MASK 0x000fffff
#define PHASE_SELF_COLLIDE (1 << 20)
#define PHASE_FLUID (1 << 21)
#define PHASE_HIDDEN (1 << 22)
#define PHASE_GAS (1 << 23)
#define PHASE_NEEDS_SMOKE (1 << 24)

bool PhasesCollide(int a, int b)
{
    return (a & PHASE_GROUP_MASK) != (b & PHASE_GROUP_MASK) || (a & b & PHASE_SELF_COLLIDE) != 0;
}

bool IsFluid(int phase)
{
    return (phase & PHASE_FLUID) != 0;
}

// Gas is a fluid with the gas flag (Flex §7.2); the flag alone does nothing.
bool IsGas(int phase)
{
    return (phase & (PHASE_FLUID | PHASE_GAS)) == (PHASE_FLUID | PHASE_GAS);
}

// Gas that leaves the simulation once no diffuse particle comes near it (Flex §7.2.2), see DrainParticles.
bool NeedsSmoke(int phase)
{
    return IsGas(phase) && (phase & PHASE_NEEDS_SMOKE) != 0;
}

// Whether two particles interact at all: they collide, or both are fluid. Fluid particles of one group always
// form one fluid (density constraint, cohesion), with or without the self-collide flag; fluids of different groups
// are different phases that still share the density (Flex §7.1).
bool PhasesInteract(int a, int b)
{
    return PhasesCollide(a, b) || (a & b & PHASE_FLUID) != 0;
}

// Friction anchor of a contact: the position its tangential displacement is measured from.
//
// A contact that already touched at the start of the step (resting contact) is anchored there, like the frictional
// attachment of Small Steps Eq. 11, whose anchor points are fixed when contacts are generated once per step. With
// one Jacobi iteration per substep, the normal corrections of a stack push particles sideways a little in every
// substep, and friction can only respond in the next one. Measured per substep, that drift is turned into velocity
// and forgotten, so stacks creep and piles slowly collapse; measured from the step start, static friction undoes it.
//
// A contact that only forms during the step is anchored at the start of the substep instead. Measured from the step
// start it would also undo the motion before the contact, which would push a particle landing at a shallow angle
// backwards.
//
// separationAtStepStart is the gap at the start of the step. A resting contact can open by a few g h^2 between
// substeps (about 1e-3 r at 8 substeps and r = 5 cm), hence the tolerance of 0.05 r.
float3 FrictionAnchor(float3 stepStart, float3 substepStart, float separationAtStepStart, float particleRadius)
{
    return separationAtStepStart <= 0.05 * particleRadius ? stepStart : substepStart;
}

// Ground plane contact C(x) = n.x + d - r >= 0 of a particle at x that was at xn at the start of the substep.
// Overlap that already existed then may only be removed at maxDepenetrationStep per substep (Small Steps Eq. 10).
// Returns the constraint value, negative when violated.
float GroundConstraint(float4 plane, float3 x, float3 xn, float particleRadius, float maxDepenetrationStep)
{
    float separation = dot(plane.xyz, x) + plane.w - particleRadius;
    float initialOverlap = max(-(dot(plane.xyz, xn) + plane.w - particleRadius), 0.0);
    return separation + max(initialOverlap - maxDepenetrationStep, 0.0);
}

// Neighbour grid: the domain is unbounded. Integer cell coordinates are hashed into a table of fixed size, so memory
// depends on the particle capacity and not on the extent of the simulation. Different cells may share a bucket;
// that only adds candidates, which BuildNeighbors rejects by comparing cell coordinates.
// 96 entries: a fluid particle lists everything within its kernel radius 4r plus the margin, about 48 neighbours at
// rest density for the default margin of 0.5 r and 65 for a margin of 1 r (see NeighborGrid).
#define MAX_NEIGHBORS 96

// Place of the k-th neighbour of sorted index i in _Neighbors. The lists of the 64 particles of a thread group are
// interleaved, first all first neighbours, then all second ones, so the threads of a group read adjacent entries.
uint NeighborEntry(uint i, uint k)
{
    return (i - i % THREAD_GROUP_SIZE) * MAX_NEIGHBORS + k * THREAD_GROUP_SIZE + i % THREAD_GROUP_SIZE;
}

int3 CellCoord(float3 position, float invCellSize)
{
    // Clamp so the conversion to int cannot overflow for absurd coordinates.
    return int3(floor(clamp(position * invCellSize, -1073741824.0, 1073741824.0)));
}

// Blocks of 4^3 cells are hashed, and the cells of a block lie next to each other in the table in Morton order. So the
// cells around a particle are mostly close together in the grid order, and with them the copies of the particle data
// that the neighbour loops read (see Neighbors.compute).
// The table must hold at least one block (64 buckets).
uint HashCell(int3 cell, uint tableMask)
{
    int3 block = cell >> 2;
    // Spatial hash of Teschner et al. 2003, followed by the murmur3 finaliser so the low bits are well mixed.
    uint h = ((uint)block.x * 73856093u) ^ ((uint)block.y * 19349663u) ^ ((uint)block.z * 83492791u);
    h ^= h >> 16;
    h *= 0x85ebca6bu;
    h ^= h >> 13;
    h *= 0xc2b2ae35u;
    h ^= h >> 16;
    uint3 low = (uint3)cell & 1u;
    uint3 high = ((uint3)cell >> 1) & 1u;
    uint morton = low.x | low.y << 1 | low.z << 2 | high.x << 3 | high.y << 4 | high.z << 5;
    return (h << 6 | morton) & tableMask;
}

#endif
