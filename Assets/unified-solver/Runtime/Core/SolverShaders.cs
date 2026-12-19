using System;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// Shaders of the solver. They live in a Resources folder so they are found in tests and included in builds
    /// without any scene wiring.
    /// </summary>
    static class SolverShaders
    {
        public const string ParticlesPath = "UnifiedSolver/Particles";
        public const string DistanceConstraintsPath = "UnifiedSolver/DistanceConstraints";
        public const string ParticleSpheresPath = "UnifiedSolver/ParticleSpheres";
        public const string ScanPath = "UnifiedSolver/Scan";
        public const string NeighborsPath = "UnifiedSolver/Neighbors";
        public const string ContactsPath = "UnifiedSolver/Contacts";
        public const string CollidersPath = "UnifiedSolver/Colliders";
        public const string SdfBakePath = "UnifiedSolver/SdfBake";

        public const int ThreadGroupSize = 64;

        public static ComputeShader LoadCompute(string path) =>
            Resources.Load<ComputeShader>(path)
            ?? throw new InvalidOperationException($"compute shader Resources/{path} not found");

        public static Shader LoadShader(string path) =>
            Resources.Load<Shader>(path)
            ?? throw new InvalidOperationException($"shader Resources/{path} not found");

        public static int GroupCount(int threads) => (threads + ThreadGroupSize - 1) / ThreadGroupSize;
    }

    /// <summary>Property ids shared by the solver kernels and the particle shaders.</summary>
    static class ShaderIds
    {
        public static readonly int Positions = Shader.PropertyToID("_Positions");
        public static readonly int PrevPositions = Shader.PropertyToID("_PrevPositions");
        public static readonly int Predicted = Shader.PropertyToID("_Predicted");
        public static readonly int StepStart = Shader.PropertyToID("_StepStart");
        public static readonly int FirstSubstep = Shader.PropertyToID("_FirstSubstep");
        public static readonly int Velocities = Shader.PropertyToID("_Velocities");
        public static readonly int Phases = Shader.PropertyToID("_Phases");
        public static readonly int Deltas = Shader.PropertyToID("_Deltas");
        public static readonly int ActiveSlots = Shader.PropertyToID("_ActiveSlots");
        public static readonly int ActiveCount = Shader.PropertyToID("_ActiveCount");
        public static readonly int WriteSlots = Shader.PropertyToID("_WriteSlots");
        public static readonly int WriteStates = Shader.PropertyToID("_WriteStates");
        public static readonly int WriteCount = Shader.PropertyToID("_WriteCount");
        public static readonly int SubstepDt = Shader.PropertyToID("_SubstepDt");
        public static readonly int Gravity = Shader.PropertyToID("_Gravity");
        public static readonly int Relaxation = Shader.PropertyToID("_Relaxation");
        public static readonly int ParticleRadius = Shader.PropertyToID("_ParticleRadius");
        public static readonly int GroundPlane = Shader.PropertyToID("_GroundPlane");
        public static readonly int MaxDepenetrationSpeed = Shader.PropertyToID("_MaxDepenetrationSpeed");
        public static readonly int StaticFriction = Shader.PropertyToID("_StaticFriction");
        public static readonly int DynamicFriction = Shader.PropertyToID("_DynamicFriction");
        public static readonly int StackUp = Shader.PropertyToID("_StackUp");
        public static readonly int StackMassScale = Shader.PropertyToID("_StackMassScale");
        public static readonly int Colliders = Shader.PropertyToID("_Colliders");
        public static readonly int ColliderCount = Shader.PropertyToID("_ColliderCount");
        public static readonly int ColliderT0 = Shader.PropertyToID("_ColliderT0");
        public static readonly int ColliderT1 = Shader.PropertyToID("_ColliderT1");
        public static readonly int SdfInfos = Shader.PropertyToID("_SdfInfos");
        public static readonly int SdfValues = Shader.PropertyToID("_SdfValues");
        public static readonly int Neighbors = Shader.PropertyToID("_Neighbors");
        public static readonly int NeighborCounts = Shader.PropertyToID("_NeighborCounts");
        public static readonly int DistanceConstraints = Shader.PropertyToID("_DistanceConstraints");
        public static readonly int DistanceLambdas = Shader.PropertyToID("_DistanceLambdas");
        public static readonly int ConstraintCount = Shader.PropertyToID("_ConstraintCount");
        public static readonly int FirstIteration = Shader.PropertyToID("_FirstIteration");
        public static readonly int SolverToWorld = Shader.PropertyToID("_SolverToWorld");
        public static readonly int BaseColor = Shader.PropertyToID("_BaseColor");
        public static readonly int KinematicColor = Shader.PropertyToID("_KinematicColor");
        public static readonly int ColorByGroup = Shader.PropertyToID("_ColorByGroup");
    }
}
