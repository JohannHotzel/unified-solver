using System;
using UnityEngine;

namespace UnifiedSolver.Rendering
{
    /// <summary>
    /// Appearance of the smoke drawn by <see cref="SmokeRenderer"/> (Flex §7.2.4): sprites that grow and fade over
    /// the lifetime of their diffuse particle, lit through a shadow map of the smoke itself.
    /// </summary>
    [Serializable]
    public sealed class SmokeSettings
    {
        [Tooltip("Colour of smoke that the main light reaches fully. Smoke in the shadow of other smoke keeps the " +
            "ambient light only.")]
        public Color color = new(0.82f, 0.82f, 0.84f, 1f);

        [Tooltip("Opacity at the centre of the sprite of a new smoke particle. It falls linearly to 0 over the " +
            "particle's lifetime (Flex §7.2.4). The sprites of dense smoke overlap a lot, so small values suit it.")]
        [Range(0f, 1f)]
        public float opacity = 0.1f;

        [Tooltip("Radius of the sprite of a new smoke particle, in particle radii of the solver.")]
        [Min(0.01f)]
        public float size = 2f;

        [Tooltip("Factor by which the sprite's radius has grown at the end of the particle's lifetime: smoke spreads " +
            "as it ages, which approximates diffusion (Flex §7.2.4).")]
        [Min(1f)]
        public float growth = 3f;

        [Tooltip("Extinction of the main light in the smoke, per metre: the light reaching a particle falls as " +
            "e^(−extinction · depth of the smoke in front of it along the light) (Flex §7.2.4). 0 lights all smoke " +
            "fully.")]
        [Min(0f)]
        public float extinction = 10f;

        [Tooltip("Distance over which a sprite fades out where it meets the scene, in sprite radii (soft " +
            "particles), so smoke cut by an object shows no hard line.")]
        [Min(0.01f)]
        public float softness = 1f;

        [Tooltip("Texels per side of the smoke's shadow map. It covers the live smoke as seen from the main light.")]
        [Range(16, 1024)]
        public int shadowResolution = 128;

        [Tooltip("Resolution of the buffer the smoke is drawn into, relative to the camera's. Smoke is soft, so half " +
            "resolution looks much the same at about a quarter of the cost; where smoke meets the scene its edge " +
            "softens by a pixel. Renderers seen by the same camera share the buffer at the finest of their scales.")]
        [Range(0.25f, 1f)]
        public float resolutionScale = 0.5f;

        [Tooltip("Most lines of that buffer. On large screens a finer buffer costs a lot and shows no more detail, " +
            "because the sprites are soft and many pixels wide.")]
        [Min(64)]
        public int maxLines = 540;
    }
}
