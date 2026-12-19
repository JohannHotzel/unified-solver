using System.Collections.Generic;
using UnityEngine;

namespace UnifiedSolver.Samples
{
    /// <summary>
    /// The sand castle of Flex Fig. 11: a cylinder of particles standing on the ground. Particles sit on a cubic
    /// lattice with a small horizontal jitter, so the columns are slightly tilted and only friction keeps them up.
    /// Used by the 02_SandCastle sample and by its acceptance test.
    /// </summary>
    public static class SandCastle
    {
        /// <summary>
        /// Positions of a castle of the given radius and height with its base centred at <paramref name="center"/>.
        /// No two particles overlap: the horizontal spacing is 2.2 r and the jitter at most 0.1 r per axis.
        /// </summary>
        public static List<Vector3> Positions(float particleRadius, float radius, float height, Vector3 center,
            int seed)
        {
            float spacing = 2.2f * particleRadius;
            float layerHeight = 2.02f * particleRadius;
            float jitter = 0.1f * particleRadius;
            int extent = Mathf.CeilToInt(radius / spacing);
            var random = new System.Random(seed);
            var positions = new List<Vector3>();

            for (float y = particleRadius; y <= height - particleRadius; y += layerHeight)
            for (int iz = -extent; iz <= extent; iz++)
            for (int ix = -extent; ix <= extent; ix++)
            {
                var offset = new Vector3(ix * spacing, 0f, iz * spacing);
                if (offset.magnitude > radius - particleRadius)
                    continue;
                offset.x += jitter * (2f * (float)random.NextDouble() - 1f);
                offset.z += jitter * (2f * (float)random.NextDouble() - 1f);
                positions.Add(center + offset + new Vector3(0f, y, 0f));
            }

            return positions;
        }
    }
}
