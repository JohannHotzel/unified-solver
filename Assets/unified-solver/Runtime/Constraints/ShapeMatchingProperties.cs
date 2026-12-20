using System;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// Material of a shape matching constraint (Flex §5, Tutorial 5.11): rigid, soft or plastic. The default is rigid.
    /// </summary>
    [Serializable]
    public struct ShapeMatchingProperties
    {
        public const float MaxCompliance = 1f;

        [Tooltip("Softness per kilogram of particle mass, in s². 0 is rigid. Every particle is pulled towards its " +
            "place in the best-fitting rigid pose like a mass on a spring of stiffness m / compliance, so " +
            "1 / sqrt(compliance) is the angular frequency at which it swings about that place, whatever the " +
            "particle size (1e-3: about 5 Hz). Like XPBD compliance this does not depend on the substep count.")]
        [Min(0f)]
        public float compliance;

        [Tooltip("Plastic flow starts when the stretch of the body (Frobenius norm of S − I) exceeds this. " +
            "Only with a creep above 0.")]
        [Min(0f)]
        public float plasticYield;

        [Tooltip("Rate in 1/s at which deformation beyond the yield becomes permanent (Tutorial 5.11.5). 0: elastic.")]
        [Min(0f)]
        public float plasticCreep;

        [Tooltip("Largest permanent deformation (Frobenius norm of Sp − I).")]
        [Min(0f)]
        public float plasticMax;

        public static ShapeMatchingProperties Rigid => default;

        public bool IsPlastic => plasticCreep > 0f && plasticMax > 0f;

        public bool IsSoft => compliance > 0f;

        internal void Validate()
        {
            if (!(compliance >= 0f) || compliance > MaxCompliance)
                throw new ArgumentOutOfRangeException(nameof(compliance), compliance,
                    $"compliance must be in [0, {MaxCompliance}] s²");
            if (!(plasticYield >= 0f) || !float.IsFinite(plasticYield))
                throw new ArgumentOutOfRangeException(nameof(plasticYield), plasticYield, "must be >= 0");
            if (!(plasticCreep >= 0f) || !float.IsFinite(plasticCreep))
                throw new ArgumentOutOfRangeException(nameof(plasticCreep), plasticCreep, "must be >= 0");
            if (!(plasticMax >= 0f) || !float.IsFinite(plasticMax))
                throw new ArgumentOutOfRangeException(nameof(plasticMax), plasticMax, "must be >= 0");
        }
    }

    /// <summary>Pose of a shape-matched body as the solver last computed it.</summary>
    public struct BodyState
    {
        /// <summary>Centre of mass of the body's particles, in solver space.</summary>
        public Vector3 centerOfMass;

        /// <summary>Rotation of the best-fitting rigid pose relative to the rest pose.</summary>
        public Quaternion rotation;

        /// <summary>
        /// Maps the body's rest space (the space its rest positions were given in) to solver space: the rigid pose,
        /// with the permanent deformation of a plastic body and, for a soft body, the best-fitting linear deformation.
        /// </summary>
        public Matrix4x4 restToSolver;
    }
}
