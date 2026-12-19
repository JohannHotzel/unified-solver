using System;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// Properties of a triangle mesh registered with <see cref="SolverCore.AddTriangleMesh"/>: aerodynamics per
    /// triangle (Flex §8) and an optional volume constraint for closed meshes (PBD §4.4, XPBD §6.5).
    /// </summary>
    [Serializable]
    public struct TriangleMeshProperties
    {
        /// <summary>
        /// Drag in kg/m³: half the air density times the drag coefficient (air: 0.6 · C_D). The drag force on a
        /// triangle is this times its area projected on the flow times the squared relative wind speed.
        /// </summary>
        public float drag;

        /// <summary>
        /// Lift in kg/m³, like <see cref="drag"/>. Lift acts perpendicular to the relative wind, in the plane of the
        /// wind and the triangle normal, and is largest at 45° (thin airfoil, Keckeisen et al. 2004).
        /// </summary>
        public float lift;

        /// <summary>Target volume as a multiple of <see cref="restVolume"/>; 0 disables the volume constraint.</summary>
        public float pressure;

        /// <summary>Signed volume of the closed mesh at rest in m³, see <see cref="TriangleMeshUtility.SignedVolume"/>.</summary>
        public float restVolume;

        /// <summary>Compliance of the volume constraint: volume change per pressure in m³/Pa. 0 is incompressible.</summary>
        public float volumeCompliance;

        internal bool HasVolume => pressure > 0f;

        internal bool HasAerodynamics => drag != 0f || lift != 0f;

        internal void Validate()
        {
            if (!(drag >= 0f) || !(lift >= 0f) || !(pressure >= 0f) || !(volumeCompliance >= 0f) ||
                float.IsInfinity(drag) || float.IsInfinity(lift) || float.IsInfinity(pressure) ||
                float.IsInfinity(volumeCompliance) || !float.IsFinite(restVolume))
                throw new ArgumentException("triangle mesh properties must be finite and drag, lift, pressure and " +
                    "compliance non-negative");
            if (HasVolume && restVolume == 0f)
                throw new ArgumentException("a volume constraint needs a non-zero rest volume");
        }
    }

    public static class TriangleMeshUtility
    {
        /// <summary>
        /// Signed volume enclosed by a closed triangle mesh (PBD Eq. 14 divided by 6). Positive for Unity's winding
        /// with outward normals.
        /// </summary>
        public static float SignedVolume(ReadOnlySpan<Vector3> positions, ReadOnlySpan<int> triangles)
        {
            if (triangles.Length % 3 != 0)
                throw new ArgumentException("triangles must hold three indices per triangle", nameof(triangles));
            if (positions.Length == 0)
                return 0f;

            // Relative to one vertex for precision; for a closed mesh the reference point does not matter.
            Vector3 c = positions[0];
            double volume = 0.0;
            for (int t = 0; t < triangles.Length; t += 3)
            {
                Vector3 a = positions[triangles[t]] - c;
                Vector3 b = positions[triangles[t + 1]] - c;
                Vector3 d = positions[triangles[t + 2]] - c;
                volume += Vector3.Dot(a, Vector3.Cross(b, d));
            }
            return (float)(volume / 6.0);
        }
    }
}
