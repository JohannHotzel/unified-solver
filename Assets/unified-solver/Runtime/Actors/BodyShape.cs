using System;
using System.Collections.Generic;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// The particles of a rigid or soft body in its rest space (Flex §5): a solid voxelization on a cubic lattice with
    /// spacing 2r, so neighbouring particles touch, plus the signed distance to the surface and its gradient at
    /// every particle, the sparse distance field of Flex §5.1 that resolves deep overlaps between bodies.
    /// </summary>
    public sealed class BodyShape
    {
        // Gradients by central differences shorter than this lie on the medial axis (two nearest surface points);
        // their direction is meaningless there, so they are stored as zero and the particle collides as a plain
        // sphere (see Contacts.compute).
        const float MedialGradientLength = 0.5f;

        BodyShape(Vector3[] positions, Vector4[] sdf, float particleRadius)
        {
            Positions = positions;
            Sdf = sdf;
            ParticleRadius = particleRadius;
        }

        /// <summary>Particle centres in rest space.</summary>
        public Vector3[] Positions { get; }

        /// <summary>
        /// Per particle: unit gradient of the signed distance in rest space (pointing out of the body, zero on the
        /// medial axis) and the signed distance itself in w, negative inside.
        /// </summary>
        public Vector4[] Sdf { get; }

        /// <summary>Particle radius the lattice was built for; the spacing is twice this.</summary>
        public float ParticleRadius { get; }

        public float Spacing => 2f * ParticleRadius;

        public int Count => Positions.Length;

        /// <summary>Volume one particle stands for (a lattice cell). Mass per particle is density times this.</summary>
        public float CellVolume => Spacing * Spacing * Spacing;

        /// <summary>Bounds of the particle spheres in rest space.</summary>
        public Bounds ParticleBounds
        {
            get
            {
                var bounds = new Bounds(Positions[0], Vector3.zero);
                foreach (Vector3 p in Positions)
                    bounds.Encapsulate(p);
                bounds.Expand(Spacing);
                return bounds;
            }
        }

        /// <summary>
        /// A box of whole particles centred on the origin: round(size / 2r) particles per axis (at least one), so the
        /// outer particle surfaces span about <paramref name="size"/>. Distances are exact.
        /// </summary>
        public static BodyShape Box(Vector3 size, float particleRadius)
        {
            CheckRadius(particleRadius);
            if (!(size.x > 0f) || !(size.y > 0f) || !(size.z > 0f) || !IsFinite(size))
                throw new ArgumentOutOfRangeException(nameof(size), size, "box size must be positive");

            float spacing = 2f * particleRadius;
            var n = new Vector3Int(
                Mathf.Max(1, Mathf.RoundToInt(size.x / spacing)),
                Mathf.Max(1, Mathf.RoundToInt(size.y / spacing)),
                Mathf.Max(1, Mathf.RoundToInt(size.z / spacing)));
            CheckCount((long)n.x * n.y * n.z);
            Vector3 half = 0.5f * spacing * (Vector3)n;

            var positions = new Vector3[n.x * n.y * n.z];
            var sdf = new Vector4[positions.Length];
            int index = 0;
            for (int z = 0; z < n.z; z++)
            for (int y = 0; y < n.y; y++)
            for (int x = 0; x < n.x; x++)
            {
                Vector3 p = spacing * new Vector3(x + 0.5f, y + 0.5f, z + 0.5f) - half;
                positions[index] = p;
                sdf[index] = BoxDistance(p, half, spacing);
                index++;
            }
            return new BodyShape(positions, sdf, particleRadius);
        }

        /// <summary>
        /// Solid voxelization of a baked mesh distance field: lattice points inside the mesh become particles. The
        /// rest space is the mesh's space times <paramref name="scale"/> (uniform, as distances must scale alike).
        /// </summary>
        public static BodyShape FromSdf(SolverSdf sdf, float particleRadius, float scale = 1f)
        {
            if (sdf == null)
                throw new ArgumentNullException(nameof(sdf));
            if (!(scale > 0f) || !float.IsFinite(scale))
                throw new ArgumentOutOfRangeException(nameof(scale), scale, "scale must be positive");
            var bounds = new Bounds();
            bounds.SetMinMax(sdf.BoundsMin * scale, sdf.BoundsMax * scale);
            return FromSignedDistance(p => scale * sdf.Sample(p / scale), bounds, particleRadius);
        }

        /// <summary>
        /// Solid voxelization of any signed distance function (negative inside) within <paramref name="bounds"/>. The
        /// lattice is centred on the bounds, so symmetric shapes get symmetric particles.
        /// </summary>
        public static BodyShape FromSignedDistance(Func<Vector3, float> distance, Bounds bounds, float particleRadius)
        {
            if (distance == null)
                throw new ArgumentNullException(nameof(distance));
            CheckRadius(particleRadius);

            float spacing = 2f * particleRadius;
            Vector3 extent = bounds.size;
            var n = new Vector3Int(
                Mathf.FloorToInt(extent.x / spacing) + 1,
                Mathf.FloorToInt(extent.y / spacing) + 1,
                Mathf.FloorToInt(extent.z / spacing) + 1);
            CheckCount((long)n.x * n.y * n.z);
            Vector3 origin = bounds.center - 0.5f * spacing * (Vector3)(n - Vector3Int.one);

            // Central differences over half a lattice spacing: wide enough that points near the medial axis are
            // recognised by a short gradient (see MedialGradientLength).
            float h = 0.5f * spacing;
            var positions = new List<Vector3>();
            var sdf = new List<Vector4>();
            for (int z = 0; z < n.z; z++)
            for (int y = 0; y < n.y; y++)
            for (int x = 0; x < n.x; x++)
            {
                Vector3 p = origin + spacing * new Vector3(x, y, z);
                float phi = distance(p);
                if (!(phi < 0f))
                    continue;
                var gradient = new Vector3(
                    distance(p + new Vector3(h, 0f, 0f)) - distance(p - new Vector3(h, 0f, 0f)),
                    distance(p + new Vector3(0f, h, 0f)) - distance(p - new Vector3(0f, h, 0f)),
                    distance(p + new Vector3(0f, 0f, h)) - distance(p - new Vector3(0f, 0f, h))) / (2f * h);
                float length = gradient.magnitude;
                gradient = length > MedialGradientLength ? gradient / length : Vector3.zero;
                positions.Add(p);
                sdf.Add(new Vector4(gradient.x, gradient.y, gradient.z, phi));
            }

            if (positions.Count == 0)
                throw new ArgumentException("the shape is thinner than the particle spacing; no particle fits");
            return new BodyShape(positions.ToArray(), sdf.ToArray(), particleRadius);
        }

        /// <summary>
        /// A ring around the y axis: <paramref name="majorRadius"/> from the axis to the centre of the tube, which has
        /// radius <paramref name="minorRadius"/>. A non-convex shape for piles (Flex Fig. 9).
        /// </summary>
        public static BodyShape Torus(float majorRadius, float minorRadius, float particleRadius)
        {
            if (!(minorRadius > 0f) || !(majorRadius > minorRadius))
                throw new ArgumentOutOfRangeException(nameof(minorRadius), "need 0 < minorRadius < majorRadius");
            float outer = majorRadius + minorRadius;
            var bounds = new Bounds(Vector3.zero, new Vector3(2f * outer, 2f * minorRadius, 2f * outer));
            return FromSignedDistance(p =>
            {
                var q = new Vector2(new Vector2(p.x, p.z).magnitude - majorRadius, p.y);
                return q.magnitude - minorRadius;
            }, bounds, particleRadius);
        }

        // Exact signed distance inside a box of half extents `half` and its gradient: the nearest face. Where faces
        // tie (edges, corners) the gradient is the normalised sum of their normals, which points out of the corner.
        // On a mid plane (a body one particle thick along that axis) both faces are equally near; that axis is left
        // out, and if no other face is as near the gradient stays zero.
        static Vector4 BoxDistance(Vector3 p, Vector3 half, float spacing)
        {
            float phi = float.NegativeInfinity;
            for (int k = 0; k < 3; k++)
                phi = Mathf.Max(phi, Mathf.Abs(p[k]) - half[k]);

            Vector3 gradient = Vector3.zero;
            float tolerance = 1e-4f * spacing;
            for (int k = 0; k < 3; k++)
            {
                if (Mathf.Abs(p[k]) - half[k] < phi - tolerance || Mathf.Abs(p[k]) < tolerance)
                    continue;
                gradient[k] = Mathf.Sign(p[k]);
            }
            gradient = gradient.normalized;
            return new Vector4(gradient.x, gradient.y, gradient.z, phi);
        }

        static void CheckRadius(float particleRadius)
        {
            if (!(particleRadius > 0f) || !float.IsFinite(particleRadius))
                throw new ArgumentOutOfRangeException(nameof(particleRadius), particleRadius, "must be positive");
        }

        static void CheckCount(long count)
        {
            if (count > SolverSettings.MaxParticleCapacity)
                throw new ArgumentException($"the lattice would have {count} points; use a larger particle radius");
        }

        static bool IsFinite(Vector3 v) => float.IsFinite(v.x) && float.IsFinite(v.y) && float.IsFinite(v.z);
    }
}
