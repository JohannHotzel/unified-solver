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
        public const string TriangleMeshesPath = "UnifiedSolver/TriangleMeshes";
        public const string SolverMeshesPath = "UnifiedSolver/SolverMeshes";
        public const string SolverMeshShaderPath = "UnifiedSolver/SolverMesh";
        public const string ShapeMatchingPath = "UnifiedSolver/ShapeMatching";
        public const string FluidsPath = "UnifiedSolver/Fluids";
        public const string FluidAnisotropyPath = "UnifiedSolver/FluidAnisotropy";
        public const string FluidSmoothingPath = "UnifiedSolver/FluidSmoothing";
        public const string FluidSurfacePath = "UnifiedSolver/FluidSurface";
        public const string SmokePath = "UnifiedSolver/Smoke";
        public const string SmokeSpritesPath = "UnifiedSolver/SmokeSprites";
        public const string FoamPath = "UnifiedSolver/Foam";
        public const string FoamSpritesPath = "UnifiedSolver/FoamSprites";
        public const string GrabPath = "UnifiedSolver/Grab";

        public const int ThreadGroupSize = 64;

        public static ComputeShader LoadCompute(string path) =>
            Resources.Load<ComputeShader>(path)
            ?? throw new InvalidOperationException($"compute shader Resources/{path} not found");

        public static Shader LoadShader(string path) =>
            Resources.Load<Shader>(path)
            ?? throw new InvalidOperationException($"shader Resources/{path} not found");

        /// <summary>Most thread groups along one dispatch dimension (D3D11 and Metal guarantee 65535).</summary>
        public const int MaxGroupsPerDimension = 65535;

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
        public static readonly int ContactCounts = Shader.PropertyToID("_ContactCounts");
        public static readonly int CountedContacts = Shader.PropertyToID("_CountedContacts");
        public static readonly int ActiveSlots = Shader.PropertyToID("_ActiveSlots");
        public static readonly int ActiveCount = Shader.PropertyToID("_ActiveCount");
        public static readonly int WriteSlots = Shader.PropertyToID("_WriteSlots");
        public static readonly int WriteStates = Shader.PropertyToID("_WriteStates");
        public static readonly int WriteCount = Shader.PropertyToID("_WriteCount");
        public static readonly int SubstepDt = Shader.PropertyToID("_SubstepDt");
        public static readonly int Gravity = Shader.PropertyToID("_Gravity");
        public static readonly int VelocityDecay = Shader.PropertyToID("_VelocityDecay");
        public static readonly int StepDt = Shader.PropertyToID("_StepDt");
        public static readonly int StepVelocityFactor = Shader.PropertyToID("_StepVelocityFactor");
        public static readonly int StepGravityFactor = Shader.PropertyToID("_StepGravityFactor");
        public static readonly int GrabSlots = Shader.PropertyToID("_GrabSlots");
        public static readonly int GrabResult = Shader.PropertyToID("_GrabResult");
        public static readonly int GrabCount = Shader.PropertyToID("_GrabCount");
        public static readonly int GrabAnchorCount = Shader.PropertyToID("_GrabAnchorCount");
        public static readonly int GrabBody = Shader.PropertyToID("_GrabBody");
        public static readonly int GrabTarget = Shader.PropertyToID("_GrabTarget");
        public static readonly int GrabMaxForce = Shader.PropertyToID("_GrabMaxForce");
        public static readonly int GrabMaxSpeed = Shader.PropertyToID("_GrabMaxSpeed");
        public static readonly int GrabMaxAcceleration = Shader.PropertyToID("_GrabMaxAcceleration");
        public static readonly int GrabResponseTime = Shader.PropertyToID("_GrabResponseTime");
        public static readonly int GrabDampingBlend = Shader.PropertyToID("_GrabDampingBlend");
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
        public static readonly int ColliderStepStart = Shader.PropertyToID("_ColliderStepStart");
        public static readonly int ColliderT1 = Shader.PropertyToID("_ColliderT1");
        public static readonly int SdfInfos = Shader.PropertyToID("_SdfInfos");
        public static readonly int SdfValues = Shader.PropertyToID("_SdfValues");
        public static readonly int Neighbors = Shader.PropertyToID("_Neighbors");
        public static readonly int NeighborCounts = Shader.PropertyToID("_NeighborCounts");
        public static readonly int DistanceConstraints = Shader.PropertyToID("_DistanceConstraints");
        public static readonly int DistanceLambdas = Shader.PropertyToID("_DistanceLambdas");
        public static readonly int DistanceBroken = Shader.PropertyToID("_DistanceBroken");
        public static readonly int BrokenList = Shader.PropertyToID("_BrokenList");
        public static readonly int BrokenListCapacity = Shader.PropertyToID("_BrokenListCapacity");
        public static readonly int RestPositions = Shader.PropertyToID("_RestPositions");
        public static readonly int ExternalDeltaV = Shader.PropertyToID("_ExternalDeltaV");
        public static readonly int UseExternalDeltaV = Shader.PropertyToID("_UseExternalDeltaV");
        public static readonly int Normals = Shader.PropertyToID("_Normals");
        public static readonly int Triangles = Shader.PropertyToID("_Triangles");
        public static readonly int Meshes = Shader.PropertyToID("_Meshes");
        public static readonly int ParticleTriangles = Shader.PropertyToID("_ParticleTriangles");
        public static readonly int TriangleRefs = Shader.PropertyToID("_TriangleRefs");
        public static readonly int MeshParticles = Shader.PropertyToID("_MeshParticles");
        public static readonly int VolumeGradients = Shader.PropertyToID("_VolumeGradients");
        public static readonly int VolumeStates = Shader.PropertyToID("_VolumeStates");
        public static readonly int MeshIndex = Shader.PropertyToID("_MeshIndex");
        public static readonly int Wind = Shader.PropertyToID("_Wind");
        public static readonly int ConstraintOrder = Shader.PropertyToID("_ConstraintOrder");
        public static readonly int Displacements = Shader.PropertyToID("_Displacements");
        public static readonly int RangeStart = Shader.PropertyToID("_RangeStart");
        public static readonly int RangeCount = Shader.PropertyToID("_RangeCount");
        public static readonly int LastIteration = Shader.PropertyToID("_LastIteration");
        public static readonly int ForceSmoothing = Shader.PropertyToID("_ForceSmoothing");
        public static readonly int BreakGroups = Shader.PropertyToID("_BreakGroups");
        public static readonly int SubstepCounter = Shader.PropertyToID("_SubstepCounter");
        public static readonly int BreakCooldown = Shader.PropertyToID("_BreakCooldown");
        public static readonly int SolverToWorld = Shader.PropertyToID("_SolverToWorld");
        public static readonly int BaseColor = Shader.PropertyToID("_BaseColor");
        public static readonly int KinematicColor = Shader.PropertyToID("_KinematicColor");
        public static readonly int ColorByGroup = Shader.PropertyToID("_ColorByGroup");
        public static readonly int ParticleFilter = Shader.PropertyToID("_ParticleFilter");
        public static readonly int WorldToSolver = Shader.PropertyToID("_WorldToSolver");
        public static readonly int BaseMap = Shader.PropertyToID("_BaseMap");
        public static readonly int Specular = Shader.PropertyToID("_Specular");
        public static readonly int Cull = Shader.PropertyToID("_Cull");
        public static readonly int MeshVertices = Shader.PropertyToID("_MeshVertices");
        public static readonly int MeshUVs = Shader.PropertyToID("_MeshUVs");
        public static readonly int VertexSlots = Shader.PropertyToID("_VertexSlots");
        public static readonly int VertexCount = Shader.PropertyToID("_VertexCount");
        public static readonly int RopeNeighbors = Shader.PropertyToID("_RopeNeighbors");
        public static readonly int RopeParticles = Shader.PropertyToID("_RopeParticles");
        public static readonly int RopeSides = Shader.PropertyToID("_RopeSides");
        public static readonly int RopeSubdivisions = Shader.PropertyToID("_RopeSubdivisions");
        public static readonly int RopeRadius = Shader.PropertyToID("_RopeRadius");
        public static readonly int SphereOffsets = Shader.PropertyToID("_SphereOffsets");
        public static readonly int SphereVertexCount = Shader.PropertyToID("_SphereVertexCount");
        public static readonly int WeightRadius = Shader.PropertyToID("_WeightRadius");
        public static readonly int Bodies = Shader.PropertyToID("_Bodies");
        public static readonly int BodyParticles = Shader.PropertyToID("_BodyParticles");
        public static readonly int BodyRestOffsets = Shader.PropertyToID("_BodyRestOffsets");
        public static readonly int BodyDeviations = Shader.PropertyToID("_BodyDeviations");
        public static readonly int BodyContacts = Shader.PropertyToID("_BodyContacts");
        public static readonly int GroundEnabled = Shader.PropertyToID("_GroundEnabled");
        public static readonly int BodyStates = Shader.PropertyToID("_BodyStates");
        public static readonly int BodyCount = Shader.PropertyToID("_BodyCount");
        public static readonly int BodyGroupsX = Shader.PropertyToID("_BodyGroupsX");
        public static readonly int OpaqueZero = Shader.PropertyToID("_OpaqueZero");
        public static readonly int SourceStates = Shader.PropertyToID("_SourceStates");
        public static readonly int CopyCount = Shader.PropertyToID("_CopyCount");
        public static readonly int ParticleSdf = Shader.PropertyToID("_ParticleSdf");
        public static readonly int ParticleBodies = Shader.PropertyToID("_ParticleBodies");
        public static readonly int BodyIndices = Shader.PropertyToID("_BodyIndices");
        public static readonly int FluidDensities = Shader.PropertyToID("_FluidDensities");
        public static readonly int FluidAllowed = Shader.PropertyToID("_FluidAllowed");
        public static readonly int FirstIteration = Shader.PropertyToID("_FirstIteration");
        public static readonly int CompressionStep = Shader.PropertyToID("_CompressionStep");
        public static readonly int CompressionDecay = Shader.PropertyToID("_CompressionDecay");
        public static readonly int FluidLambdas = Shader.PropertyToID("_FluidLambdas");
        public static readonly int FluidNormals = Shader.PropertyToID("_FluidNormals");
        public static readonly int FluidVorticity = Shader.PropertyToID("_FluidVorticity");
        public static readonly int FluidBoundary = Shader.PropertyToID("_FluidBoundary");
        public static readonly int RestSpacing = Shader.PropertyToID("_RestSpacing");
        public static readonly int BoundaryCoefficient = Shader.PropertyToID("_BoundaryCoefficient");
        public static readonly int KernelRadius = Shader.PropertyToID("_KernelRadius");
        public static readonly int Poly6Coefficient = Shader.PropertyToID("_Poly6Coefficient");
        public static readonly int SpikyCoefficient = Shader.PropertyToID("_SpikyCoefficient");
        public static readonly int InvRestDensity = Shader.PropertyToID("_InvRestDensity");
        public static readonly int SolidWeight = Shader.PropertyToID("_SolidWeight");
        public static readonly int Regularization = Shader.PropertyToID("_Regularization");
        public static readonly int ArtificialPressureScale = Shader.PropertyToID("_ArtificialPressureScale");
        public static readonly int InvArtificialPressureW = Shader.PropertyToID("_InvArtificialPressureW");
        public static readonly int ViscosityBlend = Shader.PropertyToID("_ViscosityBlend");
        public static readonly int Vorticity = Shader.PropertyToID("_Vorticity");
        public static readonly int SurfaceTension = Shader.PropertyToID("_SurfaceTension");
        public static readonly int Adhesion = Shader.PropertyToID("_Adhesion");
        public static readonly int Drains = Shader.PropertyToID("_Drains");
        public static readonly int DrainCount = Shader.PropertyToID("_DrainCount");
        public static readonly int DrainedList = Shader.PropertyToID("_DrainedList");
        public static readonly int DrainedListCapacity = Shader.PropertyToID("_DrainedListCapacity");
        public static readonly int ParkSpacing = Shader.PropertyToID("_ParkSpacing");
        public static readonly int FluidColor = Shader.PropertyToID("_FluidColor");
        public static readonly int GasStates = Shader.PropertyToID("_GasStates");
        public static readonly int GasSmoke = Shader.PropertyToID("_GasSmoke");
        public static readonly int GasBuoyancy = Shader.PropertyToID("_GasBuoyancy");
        public static readonly int GasDrag = Shader.PropertyToID("_GasDrag");
        public static readonly int GasTurbulence = Shader.PropertyToID("_GasTurbulence");
        public static readonly int GasCohesion = Shader.PropertyToID("_GasCohesion");
        public static readonly int GasHeaters = Shader.PropertyToID("_GasHeaters");
        public static readonly int GasHeaterCount = Shader.PropertyToID("_GasHeaterCount");
        public static readonly int GasCoolingFactor = Shader.PropertyToID("_GasCoolingFactor");
        public static readonly int WriteTemperature = Shader.PropertyToID("_WriteTemperature");
        public static readonly int DiffuseParticles = Shader.PropertyToID("_DiffuseParticles");
        public static readonly int DiffuseCapacity = Shader.PropertyToID("_DiffuseCapacity");
        public static readonly int DiffuseDt = Shader.PropertyToID("_DiffuseDt");
        public static readonly int DiffuseWindDecay = Shader.PropertyToID("_DiffuseWindDecay");
        public static readonly int DiffuseSolidDistance = Shader.PropertyToID("_DiffuseSolidDistance");
        public static readonly int DiffuseShapeDistance = Shader.PropertyToID("_DiffuseShapeDistance");
        public static readonly int DiffuseWrites = Shader.PropertyToID("_DiffuseWrites");
        public static readonly int DiffuseWriteCount = Shader.PropertyToID("_DiffuseWriteCount");
        public static readonly int DiffuseWriteStart = Shader.PropertyToID("_DiffuseWriteStart");
        public static readonly int DiffuseUseGrid = Shader.PropertyToID("_DiffuseUseGrid");
        public static readonly int CellStarts = Shader.PropertyToID("_CellStarts");
        public static readonly int SortedSlots = Shader.PropertyToID("_SortedSlots");
        public static readonly int SortedCount = Shader.PropertyToID("_SortedCount");
        public static readonly int SortedPositions = Shader.PropertyToID("_SortedPositions");
        public static readonly int SortedPrevPositions = Shader.PropertyToID("_SortedPrevPositions");
        public static readonly int SortedStepStart = Shader.PropertyToID("_SortedStepStart");
        public static readonly int SortedVelocities = Shader.PropertyToID("_SortedVelocities");
        public static readonly int SortedPhases = Shader.PropertyToID("_SortedPhases");
        public static readonly int SortedGasStates = Shader.PropertyToID("_SortedGasStates");
        public static readonly int TableSize = Shader.PropertyToID("_TableSize");
        public static readonly int InvCellSize = Shader.PropertyToID("_InvCellSize");
        public static readonly int FoamParticles = Shader.PropertyToID("_FoamParticles");
        public static readonly int FoamSpawned = Shader.PropertyToID("_FoamSpawned");
        public static readonly int FoamCapacity = Shader.PropertyToID("_FoamCapacity");
        public static readonly int FoamSeed = Shader.PropertyToID("_FoamSeed");
        public static readonly int FoamUseGrid = Shader.PropertyToID("_FoamUseGrid");
        public static readonly int FoamAirRate = Shader.PropertyToID("_FoamAirRate");
        public static readonly int FoamCrestRate = Shader.PropertyToID("_FoamCrestRate");
        public static readonly int FoamAirSpeed = Shader.PropertyToID("_FoamAirSpeed");
        public static readonly int FoamCrestCurvature = Shader.PropertyToID("_FoamCrestCurvature");
        public static readonly int FoamSpeed = Shader.PropertyToID("_FoamSpeed");
        public static readonly int FoamLifetime = Shader.PropertyToID("_FoamLifetime");
        public static readonly int FoamDragBlend = Shader.PropertyToID("_FoamDragBlend");
        public static readonly int FoamRise = Shader.PropertyToID("_FoamRise");
    }
}
