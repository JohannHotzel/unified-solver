using System;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver.Rendering
{
    /// <summary>
    /// The anisotropic kernel of every fluid particle for rendering (Yu &amp; Turk 2010, FluidAnisotropy.compute): a
    /// smoothed centre and an ellipsoid that follows the distribution of its neighbours. Computed once per frame
    /// from the solver's positions and neighbour lists; nothing goes back into the simulation.
    /// </summary>
    sealed class FluidAnisotropy : IDisposable
    {
        static readonly int EllipsoidsId = Shader.PropertyToID("_Ellipsoids");
        static readonly int AnisotropyRadiusId = Shader.PropertyToID("_AnisotropyRadius");
        static readonly int SmoothingId = Shader.PropertyToID("_Smoothing");
        static readonly int InvSigma0Id = Shader.PropertyToID("_InvSigma0");
        static readonly int MaxAnisotropyId = Shader.PropertyToID("_MaxAnisotropy");
        static readonly int IsolatedRadiusId = Shader.PropertyToID("_IsolatedRadius");
        static readonly int IsolatedNeighborsId = Shader.PropertyToID("_IsolatedNeighbors");
        static readonly int RadiusScaleId = Shader.PropertyToID("_RadiusScale");

        /// <summary>float4 entries per particle slot: centre, then three scaled axes.</summary>
        public const int Stride = 4;

        readonly ComputeShader shader;
        readonly int isolatedKernel;
        readonly int kernel;
        GraphicsBuffer ellipsoids;

        public FluidAnisotropy()
        {
            shader = SolverShaders.LoadCompute(SolverShaders.FluidAnisotropyPath);
            isolatedKernel = shader.FindKernel("Isolated");
            kernel = shader.FindKernel("Anisotropy");
        }

        /// <summary>
        /// <see cref="Stride"/> float4 per particle slot in solver space: the smoothed centre (w 1 if the particle is
        /// drawn), then the three orthogonal axes of its ellipsoid scaled by their radii. Null before the first
        /// <see cref="Record"/>.
        /// </summary>
        public GraphicsBuffer Ellipsoids => ellipsoids;

        /// <summary>Records the computation for the current state of <paramref name="core"/>.</summary>
        public void Record(CommandBuffer cmd, SolverCore core, FluidSurfaceSettings settings)
        {
            int capacity = core.ParticleCapacity;
            if (ellipsoids == null || ellipsoids.count != capacity * Stride)
            {
                ellipsoids?.Release();
                ellipsoids = new GraphicsBuffer(GraphicsBuffer.Target.Structured, capacity * Stride, 16)
                {
                    name = "UnifiedSolver.FluidEllipsoids",
                };
                ellipsoids.SetData(new Vector4[capacity * Stride]);
            }

            int active = core.ActiveCount;
            if (active == 0)
                return;

            settings.Validate();
            float r = core.Settings.particleRadius;
            NeighborGrid grid = core.Grid;
            foreach (int k in new[] { isolatedKernel, kernel })
            {
                cmd.SetComputeBufferParam(shader, k, ShaderIds.Positions, core.PositionBuffer);
                cmd.SetComputeBufferParam(shader, k, ShaderIds.Phases, core.PhaseBuffer);
                cmd.SetComputeBufferParam(shader, k, EllipsoidsId, ellipsoids);
            }
            cmd.SetComputeBufferParam(shader, isolatedKernel, ShaderIds.ActiveSlots, core.ActiveSlotBuffer);
            cmd.SetComputeBufferParam(shader, kernel, ShaderIds.SortedSlots, grid.SortedSlots);
            cmd.SetComputeBufferParam(shader, kernel, ShaderIds.SortedPositions, grid.SortedPositions);
            cmd.SetComputeBufferParam(shader, kernel, ShaderIds.SortedPhases, grid.SortedPhases);
            cmd.SetComputeBufferParam(shader, kernel, ShaderIds.Neighbors, grid.Neighbors);
            cmd.SetComputeBufferParam(shader, kernel, ShaderIds.NeighborCounts, grid.NeighborCounts);
            cmd.SetComputeIntParam(shader, ShaderIds.SortedCount, grid.SortedCount);
            cmd.SetComputeIntParam(shader, ShaderIds.ActiveCount, active);
            cmd.SetComputeFloatParam(shader, AnisotropyRadiusId, core.Settings.FluidKernelRadius);
            cmd.SetComputeFloatParam(shader, SmoothingId, settings.smoothing);
            cmd.SetComputeFloatParam(shader, InvSigma0Id, (float)(1.0 / (FluidSurfaceMath.Lattice.Sigma0 * r * r)));
            cmd.SetComputeFloatParam(shader, MaxAnisotropyId, settings.maxAnisotropy);
            cmd.SetComputeFloatParam(shader, IsolatedRadiusId, settings.isolatedRadius * r);
            cmd.SetComputeIntParam(shader, IsolatedNeighborsId, settings.isolatedNeighbors);
            float scale = (float)FluidSurfaceMath.InteriorRadius(settings.smoothing, settings.maxAnisotropy);
            cmd.SetComputeFloatParam(shader, RadiusScaleId, scale * r);
            cmd.DispatchCompute(shader, isolatedKernel, SolverShaders.GroupCount(active), 1, 1);
            if (grid.SortedCount > 0)
                cmd.DispatchCompute(shader, kernel, SolverShaders.GroupCount(grid.SortedCount), 1, 1);
        }

        public void Dispose()
        {
            ellipsoids?.Release();
            ellipsoids = null;
        }
    }

    /// <summary>
    /// Statistics of the weighted neighbourhood (Yu &amp; Turk Eq. 9–11, radius R = 4r) of a particle on the rest
    /// lattice of spacing 2r, which calibrate the kernels. All lengths are in particle radii r; the ratio R / spacing is
    /// the same for every solver, so they are constants.
    /// </summary>
    static class FluidSurfaceMath
    {
        public readonly struct LatticeStatistics
        {
            /// <summary>Variance per axis of a full neighbourhood, σ_0 (in r²). k_s = 1 / σ_0 scales its covariance to
            /// the identity (Yu &amp; Turk §4.2: |k_s C| ≈ 1 inside the fluid).</summary>
            public readonly double Sigma0;

            /// <summary>For a particle at a face of the lattice (all neighbours on one side): how far the weighted
            /// mean lies inside, in r, and the variances along the normal and along the face, in r².</summary>
            public readonly double FaceShift;
            public readonly double FaceNormalVariance;
            public readonly double FaceTangentVariance;

            public LatticeStatistics(double sigma0, double faceShift, double faceNormal, double faceTangent)
            {
                Sigma0 = sigma0;
                FaceShift = faceShift;
                FaceNormalVariance = faceNormal;
                FaceTangentVariance = faceTangent;
            }
        }

        public static readonly LatticeStatistics Lattice = ComputeLattice();

        /// <summary>
        /// Radius of a kernel inside the fluid, in r, such that the kernel of a particle at a flat face of the rest
        /// lattice ends at the physical surface, one particle radius beyond the particle centre. Smoothing λ moves
        /// that centre inwards by λ times <see cref="LatticeStatistics.FaceShift"/> (Yu &amp; Turk, Appendix A), so the
        /// radii grow with λ. At λ = 0: 2.40 r. The radius of the face kernel along its normal is the interior radius
        /// times its normal variance over σ_0 (Eq. 15–16), its normal variance capped at 1 / k_r of the largest.
        /// </summary>
        public static double InteriorRadius(double smoothing, double maxAnisotropy)
        {
            LatticeStatistics s = Lattice;
            double normal = Math.Max(s.FaceNormalVariance, s.FaceTangentVariance / maxAnisotropy);
            return (1.0 + smoothing * s.FaceShift) * s.Sigma0 / normal;
        }

        static LatticeStatistics ComputeLattice()
        {
            const double radius = SolverSettings.FluidKernelRadiusFactor;
            const double spacing = 2.0;
            int n = (int)Math.Ceiling(radius / spacing);
            double fullWeight = 0.0, fullMoment = 0.0;
            double faceWeight = 0.0, faceFirst = 0.0, faceNormal = 0.0, faceTangent = 0.0;
            for (int z = -n; z <= n; z++)
            for (int y = -n; y <= n; y++)
            for (int x = -n; x <= n; x++)
            {
                double d = spacing * Math.Sqrt(x * x + y * y + z * z);
                if (d >= radius)
                    continue;
                double q = d / radius;
                double w = 1.0 - q * q * q;
                fullWeight += w;
                fullMoment += w * (spacing * x) * (spacing * x);
                if (z > 0)
                    continue;
                faceWeight += w;
                faceFirst += w * spacing * z;
                faceNormal += w * (spacing * z) * (spacing * z);
                faceTangent += w * (spacing * x) * (spacing * x);
            }
            double mean = faceFirst / faceWeight;
            return new LatticeStatistics(fullMoment / fullWeight, -mean, faceNormal / faceWeight - mean * mean,
                faceTangent / faceWeight);
        }
    }
}
