using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// SPH kernels of the fluid (Müller et al. 2003) and the reference values the density constraint is measured
    /// against. Mirrors Fluids.compute.
    /// <para>
    /// The density constraint uses the Spiky kernel for the density and its own gradient for the corrections, so that
    /// each correction is the projection of the constraint it is computed from. PBF §3 takes the density from Poly6
    /// and the gradient from Spiky; that gradient is not the one of the density it corrects, and in a resting pool the
    /// corrections pumped energy into the fluid until it boiled (kinetic energy 30–500 J in a column of 512 particles,
    /// growing as the time step shrinks). Poly6 with its own gradient lets the fluid settle but clusters, because its
    /// gradient vanishes between close particles (the column sank by 7 %). Spiky with its own gradient settles to rest
    /// and keeps its volume. Poly6 remains the weight of XSPH viscosity and of the artificial pressure.
    /// </para>
    /// </summary>
    static class FluidKernels
    {
        /// <summary>Poly6 kernel W(r) = 315 / (64 π h³) (1 − (r/h)²)³.</summary>
        public static double Poly6(double r, double h)
        {
            if (r >= h)
                return 0.0;
            double t = 1.0 - r * r / (h * h);
            return 315.0 / (64.0 * Mathf.PI * h * h * h) * t * t * t;
        }

        /// <summary>Spiky kernel W(r) = 15 / (π h³) (1 − r/h)³, the kernel of the fluid density.</summary>
        public static double Spiky(double r, double h)
        {
            if (r >= h)
                return 0.0;
            double t = 1.0 - r / h;
            return 15.0 / (Mathf.PI * h * h * h) * t * t * t;
        }

        /// <summary>Length of the Spiky kernel gradient, 45 / (π h⁴) (1 − r/h)².</summary>
        public static double SpikyGradient(double r, double h)
        {
            if (r >= h)
                return 0.0;
            double t = 1.0 - r / h;
            return 45.0 / (Mathf.PI * h * h * h * h) * t * t;
        }

        /// <summary>
        /// Rest density n0 of the density constraint (PBF Eq. 1): the Spiky kernel sum, self included, over a cubic
        /// lattice of spacing <paramref name="spacing"/>. A fluid sampled on that lattice is exactly at rest density,
        /// as in the reference configuration of PCISPH that PBF §3 refers to. Particles count with mass 1; masses enter
        /// through the inverse masses of the update (Flex §7.1.1). For h = 2d it is 1.2359 / d³: a kernel sum, not
        /// the number density 1 / d³, because the self term of the peaked kernel is large. Volumes are therefore
        /// taken from the lattice cell d³ (Fluids.compute).
        /// </summary>
        public static double RestDensity(double h, double spacing)
        {
            double sum = 0.0;
            int n = Mathf.CeilToInt((float)(h / spacing));
            for (int z = -n; z <= n; z++)
            for (int y = -n; y <= n; y++)
            for (int x = -n; x <= n; x++)
                sum += Spiky(spacing * System.Math.Sqrt(x * x + y * y + z * z), h);
            return sum;
        }

        /// <summary>
        /// Σ_j |∇W(x_i − x_j)|² over the same lattice: the denominator of the density constraint (PBF Eq. 9) of a
        /// particle at rest density, times n0² and per unit inverse mass (the particle's own gradient vanishes by
        /// symmetry).
        /// </summary>
        public static double ReferenceGradientSum(double h, double spacing)
        {
            double sum = 0.0;
            int n = Mathf.CeilToInt((float)(h / spacing));
            for (int z = -n; z <= n; z++)
            for (int y = -n; y <= n; y++)
            for (int x = -n; x <= n; x++)
            {
                if (x == 0 && y == 0 && z == 0)
                    continue;
                double g = SpikyGradient(spacing * System.Math.Sqrt(x * x + y * y + z * z), h);
                sum += g * g;
            }
            return sum;
        }

        /// <summary>
        /// Profile of a boundary layer: a layer of particles with areal density 1 / d², spread evenly over a plane at
        /// distance z &lt; h, adds c P(z) to the Spiky sum, with P(z) = u⁴ / 4 − u⁵ / 5, u = 1 − z/h (the kernel
        /// integrated over the plane gives c = 30 / (h d²)).
        /// </summary>
        public static double BoundaryLayerProfile(double z, double h)
        {
            if (z >= h)
                return 0.0;
            double u = 1.0 - z / h;
            double u4 = u * u * u * u;
            return u4 / 4.0 - u4 * u / 5.0;
        }

        /// <summary>
        /// Coefficient c of <see cref="BoundaryLayerProfile"/>, fitted to the lattice that defines the rest density
        /// instead of integrated: the layers below the bottom layer of a cubic lattice (z = d, 2d, ...) are summed
        /// site by site, so that a lattice resting on a surface is exactly at rest density there too. For h = 2d
        /// this is 0.2 % below the integral.
        /// </summary>
        public static double BoundaryLayerCoefficient(double h, double spacing)
        {
            double lattice = 0.0;
            double profile = 0.0;
            int n = Mathf.CeilToInt((float)(h / spacing));
            for (int layer = 1; layer * spacing < h; layer++)
            {
                double z = layer * spacing;
                profile += BoundaryLayerProfile(z, h);
                for (int y = -n; y <= n; y++)
                for (int x = -n; x <= n; x++)
                    lattice += Spiky(System.Math.Sqrt(z * z + spacing * spacing * (x * x + y * y)), h);
            }
            return lattice / profile;
        }

        /// <summary>
        /// Density that a solid half-space adds to a fluid particle at distance <paramref name="distance"/> in front
        /// of its surface: layers d apart, the first d / 2 behind the surface, as the fluid's rest lattice continued
        /// into the solid (BoundaryDensity in Fluids.compute). A particle inside the solid counts as at its surface.
        /// <paramref name="coefficient"/> is <see cref="BoundaryLayerCoefficient"/>.
        /// </summary>
        public static double BoundaryDensity(double distance, double h, double spacing, double coefficient)
        {
            double sum = 0.0;
            for (double z = System.Math.Max(distance, 0.0) + 0.5 * spacing; z < h; z += spacing)
                sum += coefficient * BoundaryLayerProfile(z, h);
            return sum;
        }
    }
}
