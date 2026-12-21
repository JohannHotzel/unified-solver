using System;
using UnityEngine;

namespace UnifiedSolver.Rendering
{
    /// <summary>How a fluid absorbs and colours the light that passes through it (van der Laan et al. 2009, Eq. 14).</summary>
    [Serializable]
    public struct FluidAppearance
    {
        [Tooltip("Absorption per metre of fluid for red, green and blue (Beer–Lambert). The background seen through a " +
            "thickness d keeps exp(-absorption d) of its light. Clear water absorbs red most.")]
        public Vector3 absorption;

        [Tooltip("Colour of the fluid itself, lit by the scene: it replaces the background as much as the fluid " +
            "absorbs. Dark for clear water, bright for milky or opaque liquids.")]
        public Color color;

        public static FluidAppearance Water => new()
        {
            absorption = new Vector3(2.4f, 0.65f, 0.35f),
            color = new Color(0.02f, 0.12f, 0.16f),
        };
    }

    /// <summary>What the fluid surface shows: the shaded fluid, or one of its intermediate results.</summary>
    public enum FluidSurfaceDebugView
    {
        /// <summary>The shaded fluid.</summary>
        None,

        /// <summary>World-space normals of the smoothed surface, mapped from [-1, 1] to [0, 1].</summary>
        Normals,

        /// <summary>The thickness: black for none, white for a metre and more.</summary>
        Thickness,

        /// <summary>The smoothed surface as grey diffuse material under the main light, to show its shape.</summary>
        Diffuse,
    }

    /// <summary>The appearance of the fluid particles of one group (<see cref="FluidSettings.group"/>).</summary>
    [Serializable]
    public struct FluidGroupAppearance
    {
        [Range(0, ParticlePhase.GroupMask)]
        public int group;

        public FluidAppearance appearance;
    }

    /// <summary>
    /// Settings of the screen-space fluid surface (<see cref="FluidSurfaceRenderer"/>): the anisotropic kernels of Yu &amp;
    /// Turk 2010, the curvature flow of van der Laan et al. 2009 and the shading.
    /// </summary>
    [Serializable]
    public sealed class FluidSurfaceSettings
    {
        [Header("Particles (Yu & Turk 2010)")]
        [Tooltip("Laplacian smoothing of the kernel centres, λ of Yu & Turk Eq. 6: 0 keeps the particle positions, 1 " +
            "moves each to the weighted mean of its neighbours. Smoothing pulls the surface inwards (Yu & Turk, " +
            "Appendix A); the radii grow with it so a flat surface stays in place, and above about 0.25 particles " +
            "below the surface start to show through. The curvature flow smooths the surface without this.")]
        [Range(0f, 1f)]
        public float smoothing = 0f;

        [Tooltip("Largest ratio between the radii of an ellipsoid, k_r of Yu & Turk Eq. 15. 1 draws spheres.")]
        [Range(1f, 16f)]
        public float maxAnisotropy = 4f;

        [Tooltip("Particles with at most this many fluid neighbours are drawn as spheres (N_ε of Yu & Turk Eq. 15).")]
        [Range(0, 32)]
        public int isolatedNeighbors = 6;

        [Tooltip("Radius of such an isolated particle, in particle radii (k_n of Yu & Turk Eq. 15).")]
        [Range(0.25f, 2f)]
        public float isolatedRadius = 1f;

        [Header("Screen space (van der Laan et al. 2009)")]
        [Tooltip("Resolution of the fluid buffers relative to the camera. Lower is faster and smooths further for the " +
            "same number of iterations (van der Laan §3.5.1).")]
        [Range(0.25f, 1f)]
        public float resolutionScale = 0.5f;

        [Tooltip("Curvature flow iterations per frame (van der Laan §3.2). Where several renderers draw, the largest " +
            "count applies to all.")]
        [Range(0, 200)]
        public int smoothingIterations = 40;

        [Tooltip("How far the curvature flow smooths, in particle radii (the diffusion length of all iterations). Near " +
            "the camera, the stability of the explicit iteration limits it further.")]
        [Range(0f, 8f)]
        public float smoothingLength = 2f;

        [Tooltip("A depth step between neighbouring pixels larger than this, in particle radii, is a silhouette: no " +
            "smoothing across it.")]
        [Range(0.5f, 16f)]
        public float discontinuityThreshold = 4f;

        [Tooltip("Standard deviation of the Gaussian over which each particle spreads its fluid in the thickness, " +
            "in particle radii. Below 1 the particle lattice shows through.")]
        [Range(0.5f, 2f)]
        public float thicknessSpread = 1f;

        [Header("Shading")]
        public FluidAppearance appearance = FluidAppearance.Water;

        [Tooltip("Reflectance at normal incidence (Schlick's Fresnel term). Water: 0.02.")]
        [Range(0f, 1f)]
        public float fresnel = 0.02f;

        [Tooltip("How far the background is displaced per metre of fluid along the surface normal (van der Laan Eq. 15).")]
        [Range(0f, 2f)]
        public float refraction = 0.25f;

        [Tooltip("Thickness beyond which the refraction grows no further, in metres.")]
        [Min(0f)]
        public float maxRefractionThickness = 0.5f;

        [Tooltip("Strength of the highlight of the main light.")]
        [Range(0f, 4f)]
        public float specular = 1f;

        [Tooltip("Exponent of the highlight (Blinn-Phong).")]
        [Range(1f, 4096f)]
        public float shininess = 600f;

        [Header("Debug")]
        [Tooltip("Show an intermediate result instead of the shaded fluid.")]
        public FluidSurfaceDebugView debugView = FluidSurfaceDebugView.None;

        internal void Validate()
        {
            smoothing = Mathf.Clamp01(smoothing);
            maxAnisotropy = Mathf.Max(1f, maxAnisotropy);
            isolatedNeighbors = Mathf.Max(0, isolatedNeighbors);
            isolatedRadius = Mathf.Max(0.01f, isolatedRadius);
            resolutionScale = Mathf.Clamp(resolutionScale, 0.1f, 1f);
            smoothingIterations = Mathf.Max(0, smoothingIterations);
            smoothingLength = Mathf.Max(0f, smoothingLength);
            discontinuityThreshold = Mathf.Max(0.01f, discontinuityThreshold);
            thicknessSpread = Mathf.Max(0.01f, thicknessSpread);
            maxRefractionThickness = Mathf.Max(0f, maxRefractionThickness);
            shininess = Mathf.Max(1f, shininess);
        }
    }
}
