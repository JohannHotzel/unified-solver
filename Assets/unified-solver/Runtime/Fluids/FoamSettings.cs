using System;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// Spray, foam and bubbles that liquid creates where it traps air or breaks (Ihmsen et al. 2012, Foam.compute).
    /// They are drawn by <see cref="Rendering.FoamRenderer"/> and do not act on anything. The three ranges say from which
    /// value on there is any foam, and from which value on there is most.
    /// </summary>
    [Serializable]
    public sealed class FoamSettings
    {
        public const int MaxParticleCapacity = 1 << 20;
        public const float MaxRate = 1000f;

        [Tooltip("Size of the pool of spray, foam and bubbles; when it is full, new ones replace the oldest. " +
            "0: no foam. Read when the solver is created.")]
        [Min(0)]
        public int maxParticles = 0;

        [Tooltip("New particles per second and liquid particle where water crashes into water and traps air.")]
        [Range(0f, MaxRate)]
        public float trappedAir = 25f;

        [Tooltip("New particles per second and liquid particle on the crests of breaking waves.")]
        [Range(0f, MaxRate)]
        public float waveCrests = 25f;

        [Tooltip("Speed in m/s at which liquid closes in on itself, for trapped air.")]
        public Vector2 closingSpeed = new(0.3f, 1.5f);

        [Tooltip("Bend of the surface at wave crests: 1 - cos of the angle between neighbouring surface normals.")]
        public Vector2 crestCurvature = new(0.15f, 0.5f);

        [Tooltip("Speed of the liquid in m/s. Slow liquid makes no foam, whatever it does.")]
        public Vector2 speed = new(0.6f, 2f);

        [Tooltip("Shortest and longest life of a particle in seconds.")]
        public Vector2 lifetime = new(1.5f, 4f);

        [Tooltip("Speed in m/s at which bubbles rise through the liquid.")]
        [Min(0f)]
        public float riseSpeed = 0.4f;

        [Tooltip("How fast bubbles and foam take on the velocity of the liquid around them, and how fast " +
            "drops on a surface come to rest, in 1/s.")]
        [Min(0f)]
        public float drag = 20f;

        internal void Validate()
        {
            maxParticles = Mathf.Clamp(maxParticles, 0, MaxParticleCapacity);
            trappedAir = Clamp(trappedAir, MaxRate, 25f);
            waveCrests = Clamp(waveCrests, MaxRate, 25f);
            closingSpeed = Range(closingSpeed, new Vector2(0.3f, 1.5f));
            crestCurvature = Range(crestCurvature, new Vector2(0.15f, 0.5f));
            speed = Range(speed, new Vector2(0.6f, 2f));
            lifetime = Range(lifetime, new Vector2(1.5f, 4f));
            riseSpeed = Clamp(riseSpeed, 100f, 0.4f);
            drag = Clamp(drag, 1000f, 20f);
        }

        static float Clamp(float value, float max, float fallback) =>
            float.IsNaN(value) ? fallback : Mathf.Clamp(value, 0f, max);

        // Both ends at least 0, the second not below the first.
        static Vector2 Range(Vector2 range, Vector2 fallback)
        {
            if (!float.IsFinite(range.x) || !float.IsFinite(range.y))
                return fallback;
            float from = Mathf.Max(range.x, 0f);
            return new Vector2(from, Mathf.Max(range.y, from));
        }
    }
}
