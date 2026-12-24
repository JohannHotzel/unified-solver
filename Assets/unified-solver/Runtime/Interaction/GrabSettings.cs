using System;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// How strongly and how fast <see cref="SolverCore.Grab"/> drags. The force is bounded, so whatever is held gives
    /// way when it is caught behind something or pinned.
    /// </summary>
    [Serializable]
    public struct GrabSettings
    {
        [Tooltip("Force of the hand as an acceleration of the whole held object, in m/s². It has to exceed gravity " +
            "to lift the object.")]
        [Min(0.1f)]
        public float maxAcceleration;

        [Tooltip("Speed limit of the held point in m/s.")]
        [Min(0.1f)]
        public float maxSpeed;

        [Tooltip("Seconds in which the held point closes in on the target. Smaller follows more tightly.")]
        [Min(0.001f)]
        public float responseTime;

        [Tooltip("Rate in 1/s at which a held object stops swinging about the held point.")]
        [Min(0f)]
        public float damping;

        [Tooltip("Cloth and ropes are held at the particles within this many particle radii (soft bodies at a third " +
            "of their particles, if that is more). A small patch lags behind when it pulls a large cloth.")]
        [Min(0f)]
        public float patchRadius;

        [Tooltip("Of loose particles (sand, fluid), those within this many particle radii are taken.")]
        [Min(0f)]
        public float handfulRadius;

        [Tooltip("Rate in 1/s at which the particles of a handful take on each other's velocity.")]
        [Min(0f)]
        public float handfulDamping;

        public static GrabSettings Default => new()
        {
            maxAcceleration = 50f,
            maxSpeed = 5f,
            responseTime = 0.04f,
            damping = 2f,
            patchRadius = 5f,
            handfulRadius = 6f,
            handfulDamping = 30f,
        };

        /// <summary>Clamps all values into their valid ranges. NaN falls back to the default.</summary>
        public void Validate()
        {
            GrabSettings d = Default;
            maxAcceleration = Clamp(maxAcceleration, 0.1f, 1e4f, d.maxAcceleration);
            maxSpeed = Clamp(maxSpeed, 0.1f, 1e3f, d.maxSpeed);
            responseTime = Clamp(responseTime, 1e-3f, 10f, d.responseTime);
            damping = Clamp(damping, 0f, 1e3f, d.damping);
            patchRadius = Clamp(patchRadius, 0f, 100f, d.patchRadius);
            handfulRadius = Clamp(handfulRadius, 0f, 100f, d.handfulRadius);
            handfulDamping = Clamp(handfulDamping, 0f, 1e3f, d.handfulDamping);
        }

        static float Clamp(float value, float min, float max, float fallback) =>
            float.IsNaN(value) ? fallback : Mathf.Clamp(value, min, max);
    }
}
