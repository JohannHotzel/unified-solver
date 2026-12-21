using System;
using System.Collections.Generic;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    /// <summary>Scenes and measurements shared by the fluid tests.</summary>
    static class FluidTestUtility
    {
        public const float G = 9.81f;

        /// <summary>
        /// The configuration of the PBF bunny drop (PBF §8, Fig. 3–4): 4 steps of 1/240 s per frame of 1/60 s with
        /// 10 density iterations each. A PBF "sub-step" includes the neighbour search, so it is a step here.
        /// </summary>
        public static SolverSettings PbfSettings(int maxParticles, float particleRadius = 0.05f) => new()
        {
            timeStep = 1f / 240f,
            substeps = 1,
            iterations = 10,
            maxParticles = maxParticles,
            particleRadius = particleRadius,
            gravity = new Vector3(0f, -G, 0f),
            groundPlane = true,
        };

        /// <summary>
        /// Four walls around [-halfX, halfX] x [-halfZ, halfZ], from <paramref name="below"/> under the ground up to
        /// height.
        /// </summary>
        public static SolverColliderShape[] Walls(float halfX, float halfZ, float height, float below = 0f)
        {
            const float t = 0.1f;
            float halfHeight = 0.5f * (height + below);
            var alongZ = new Vector3(t, halfHeight, halfZ + 2f * t);
            var alongX = new Vector3(halfX + 2f * t, halfHeight, t);
            float y = halfHeight - below;
            return new[]
            {
                Frictionless(SolverColliderShape.Box(101, new Vector3(halfX + t, y, 0f), Quaternion.identity, alongZ)),
                Frictionless(SolverColliderShape.Box(102, new Vector3(-halfX - t, y, 0f), Quaternion.identity, alongZ)),
                Frictionless(SolverColliderShape.Box(103, new Vector3(0f, y, halfZ + t), Quaternion.identity, alongX)),
                Frictionless(SolverColliderShape.Box(104, new Vector3(0f, y, -halfZ - t), Quaternion.identity, alongX)),
            };
        }

        static SolverColliderShape Frictionless(SolverColliderShape shape)
        {
            shape.staticFriction = 0f;
            shape.dynamicFriction = 0f;
            return shape;
        }

        /// <summary>
        /// The planes of the ground and of the inner faces of <see cref="Walls"/>, as (normal, offset) with the
        /// distance n·x + offset in front of them, for <see cref="Densities"/>.
        /// </summary>
        public static Vector4[] GroundAndWalls(float halfX, float halfZ) => new[]
        {
            new Vector4(0f, 1f, 0f, 0f),
            new Vector4(1f, 0f, 0f, halfX),
            new Vector4(-1f, 0f, 0f, halfX),
            new Vector4(0f, 0f, 1f, halfZ),
            new Vector4(0f, 0f, -1f, halfZ),
        };

        /// <summary>
        /// Density over rest density of every particle in <paramref name="fluid"/>, computed on the CPU from the
        /// positions as the solver defines it (Fluids.compute): the Spiky kernel with h = 4r over all fluid particles
        /// of <paramref name="fluid"/> and, with weight s, over <paramref name="solids"/> and the half-spaces behind
        /// <paramref name="planes"/> (BoundaryDensity, combined as in ShapesDensity), against the lattice rest
        /// density of spacing 2r. With <paramref name="poly6"/> the Poly6 kernel instead and no planes: the number
        /// density PBF §3 measures, for comparison.
        /// </summary>
        public static float[] Densities(IReadOnlyList<Vector3> fluid, IReadOnlyList<Vector3> solids, float particleRadius,
            float solidWeight = 1f, IReadOnlyList<Vector4> planes = null, bool poly6 = false)
        {
            double h = SolverSettings.FluidKernelRadiusFactor * particleRadius;
            double spacing = 2.0 * particleRadius;
            double n0 = poly6 ? Poly6RestDensity(h, spacing) : FluidKernels.RestDensity(h, spacing);
            double coefficient = FluidKernels.BoundaryLayerCoefficient(h, spacing);
            var grid = new Dictionary<Vector3Int, List<(Vector3 p, float weight)>>();
            void Insert(Vector3 p, float weight)
            {
                Vector3Int key = Vector3Int.FloorToInt(p / (float)h);
                if (!grid.TryGetValue(key, out var list))
                    grid[key] = list = new List<(Vector3, float)>();
                list.Add((p, weight));
            }
            foreach (Vector3 p in fluid)
                Insert(p, 1f);
            if (solids != null)
            {
                foreach (Vector3 p in solids)
                    Insert(p, solidWeight);
            }

            var result = new float[fluid.Count];
            for (int i = 0; i < fluid.Count; i++)
            {
                Vector3 x = fluid[i];
                Vector3Int key = Vector3Int.FloorToInt(x / (float)h);
                double sum = 0.0;
                for (int dz = -1; dz <= 1; dz++)
                for (int dy = -1; dy <= 1; dy++)
                for (int dx = -1; dx <= 1; dx++)
                {
                    if (!grid.TryGetValue(key + new Vector3Int(dx, dy, dz), out var list))
                        continue;
                    foreach ((Vector3 p, float weight) in list)
                    {
                        double r = Vector3.Distance(x, p);
                        sum += weight * (poly6 ? FluidKernels.Poly6(r, h) : FluidKernels.Spiky(r, h));
                    }
                }
                if (planes != null && !poly6)
                {
                    double free = 1.0;
                    foreach (Vector4 plane in planes)
                    {
                        double distance = Vector3.Dot(plane, x) + plane.w;
                        double boundary = FluidKernels.BoundaryDensity(distance, h, spacing, coefficient);
                        free *= 1.0 - Math.Min(boundary / n0, 1.0);
                    }
                    sum += solidWeight * (1.0 - free) * n0;
                }
                result[i] = (float)(sum / n0);
            }
            return result;
        }

        public static float Max(float[] values)
        {
            float max = float.NegativeInfinity;
            foreach (float value in values)
                max = Mathf.Max(max, value);
            return max;
        }

        static double Poly6RestDensity(double h, double spacing)
        {
            double sum = 0.0;
            for (int z = -2; z <= 2; z++)
            for (int y = -2; y <= 2; y++)
            for (int x = -2; x <= 2; x++)
                sum += FluidKernels.Poly6(spacing * Math.Sqrt(x * x + y * y + z * z), h);
            return sum;
        }

        /// <summary>Smallest distance between any two of the points (hash grid of cell `cell`; pairs beyond it
        /// report `cell`).</summary>
        public static float ClosestPair(IReadOnlyList<Vector3> points, float cell)
        {
            var grid = new Dictionary<Vector3Int, List<int>>();
            for (int i = 0; i < points.Count; i++)
            {
                Vector3Int key = Vector3Int.FloorToInt(points[i] / cell);
                if (!grid.TryGetValue(key, out List<int> list))
                    grid[key] = list = new List<int>();
                list.Add(i);
            }
            float closest = cell;
            for (int i = 0; i < points.Count; i++)
            {
                Vector3Int key = Vector3Int.FloorToInt(points[i] / cell);
                for (int dz = -1; dz <= 1; dz++)
                for (int dy = -1; dy <= 1; dy++)
                for (int dx = -1; dx <= 1; dx++)
                {
                    if (!grid.TryGetValue(key + new Vector3Int(dx, dy, dz), out List<int> list))
                        continue;
                    foreach (int j in list)
                    {
                        if (j > i)
                            closest = Mathf.Min(closest, Vector3.Distance(points[i], points[j]));
                    }
                }
            }
            return closest;
        }

        public static bool IsFinite(Vector3 v) => float.IsFinite(v.x) && float.IsFinite(v.y) && float.IsFinite(v.z);

        /// <summary>
        /// Generalized winding number of point p with respect to the listed triangles (Jacobson et al. 2013): the
        /// sum of their signed solid angles over 4π (Van Oosterom & Strackee). 1 inside and 0 outside a closed,
        /// outward oriented surface; for a surface with holes, the solid angle of the holes is missing, so points deep
        /// inside an open bag still come out near 1.
        /// </summary>
        public static double WindingNumber(Vector3 p, IReadOnlyList<Vector3> vertices, int[] triangles,
            Func<int, bool> includeTriangle)
        {
            double sum = 0.0;
            for (int t = 0; t < triangles.Length / 3; t++)
            {
                if (!includeTriangle(t))
                    continue;
                Vector3 a = vertices[triangles[3 * t]] - p;
                Vector3 b = vertices[triangles[3 * t + 1]] - p;
                Vector3 c = vertices[triangles[3 * t + 2]] - p;
                double la = a.magnitude, lb = b.magnitude, lc = c.magnitude;
                double numerator = Vector3.Dot(a, Vector3.Cross(b, c));
                double denominator = la * lb * lc + Vector3.Dot(a, b) * lc + Vector3.Dot(b, c) * la +
                    Vector3.Dot(c, a) * lb;
                sum += 2.0 * Math.Atan2(numerator, denominator);
            }
            return sum / (4.0 * Math.PI);
        }

        /// <summary>Total energy Σ m (v² / 2 + g y) of the listed slots.</summary>
        public static double Energy(ParticleState[] particles, IEnumerable<int> slots)
        {
            double energy = 0.0;
            foreach (int slot in slots)
            {
                ParticleState s = particles[slot];
                if (s.inverseMass <= 0f)
                    continue;
                double m = 1.0 / s.inverseMass;
                energy += m * (0.5 * s.velocity.sqrMagnitude + G * s.position.y);
            }
            return energy;
        }

        public static List<Vector3> Positions(ParticleState[] particles, IEnumerable<int> slots)
        {
            var result = new List<Vector3>();
            foreach (int slot in slots)
                result.Add(particles[slot].position);
            return result;
        }
    }
}
