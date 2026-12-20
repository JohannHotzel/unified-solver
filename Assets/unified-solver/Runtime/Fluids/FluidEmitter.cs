using System;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// Emits fluid from a disc: whenever the fluid leaving the disc at <see cref="Speed"/> has advanced one particle
    /// spacing 2r, a new layer of particles is placed on the disc, so the stream starts at rest density. The layers
    /// are cut from the square lattice and spread 5 % wider (see LayerSpread), so the stream is a regular piece of
    /// fluid slightly below the rest density: an irregular layout (an earlier sunflower spiral) packs some pairs
    /// closer than 2r, and the density correction turned that into velocities of several m/s at the nozzle. Layers
    /// that fell due during a longer interval are placed where they would be by now. The emitted particles belong to a
    /// <see cref="FluidInstance"/>, which frees them when they reach a drain. Driven by simulated time; the
    /// <see cref="SolverFluidEmitter"/> component calls <see cref="Advance"/> every frame.
    /// </summary>
    public sealed class FluidEmitter : IDisposable
    {
        // Spacing of the points of a layer over the rest spacing 2r. A stream at exactly the rest density sits on the
        // edge of the unilateral density constraint: rounding makes a layer a little slower, the next layer is placed
        // as if it were not and compresses it, and the corrections grew into kicks of several m/s (particles flew out
        // of the stream). 5 % wider leaves the stream at about 0.9 of the rest density, so it only compresses where
        // it lands; a layer still holds the same number of particles, so the mass flow is unchanged.
        const float LayerSpread = 1.05f;

        readonly SolverCore core;
        readonly float spacing;
        Vector2[] disc = Array.Empty<Vector2>();
        float discRadius = -1f;
        Vector3[] layer = Array.Empty<Vector3>();
        float pending;   // fluid column advanced since the last layer, in metres

        public FluidEmitter(SolverCore core, FluidSettings settings)
        {
            this.core = core ?? throw new ArgumentNullException(nameof(core));
            Fluid = new FluidInstance(core, settings);
            spacing = 2f * core.Settings.particleRadius;
        }

        /// <summary>The emitted particles still in the solver.</summary>
        public FluidInstance Fluid { get; }

        /// <summary>Exit speed in m/s along the disc's normal.</summary>
        public float Speed { get; set; } = 2f;

        /// <summary>Radius of the disc in metres.</summary>
        public float Radius { get; set; } = 0.1f;

        /// <summary>Emission pauses while the instance holds this many particles. 0: no limit.</summary>
        public int MaxParticles { get; set; }

        /// <summary>Layers that could not be placed because the pool or <see cref="MaxParticles"/> was full.</summary>
        public long SkippedLayers { get; private set; }

        /// <summary>Particles per layer for the current radius: about the disc area over (2r)².</summary>
        public int ParticlesPerLayer
        {
            get
            {
                UpdateDisc();
                return disc.Length;
            }
        }

        /// <summary>
        /// Emits the layers that fell due during <paramref name="deltaTime"/> seconds of simulated time, from a disc
        /// centred on <paramref name="position"/> whose normal (the stream direction) is
        /// <c>rotation · forward</c>, all in solver space.
        /// </summary>
        public void Advance(float deltaTime, Vector3 position, Quaternion rotation)
        {
            if (!(deltaTime > 0f) || !(Speed > 0f) || !float.IsFinite(deltaTime) || !float.IsFinite(Speed))
                return;
            UpdateDisc();
            Vector3 direction = rotation * Vector3.forward;
            Vector3 velocity = direction * Speed;
            pending += Speed * deltaTime;

            while (pending >= spacing)
            {
                pending -= spacing;
                // This layer left the disc `pending / Speed` seconds ago.
                Vector3 center = position + direction * pending;
                if (MaxParticles > 0 && Fluid.Count + disc.Length > MaxParticles)
                {
                    SkippedLayers++;
                    continue;
                }
                for (int i = 0; i < disc.Length; i++)
                    layer[i] = center + rotation * new Vector3(disc[i].x, disc[i].y, 0f);
                if (!Fluid.Add(layer.AsSpan(0, disc.Length), velocity))
                    SkippedLayers++;
            }
        }

        public void Dispose() => Fluid.Dispose();

        // The round(area / (2r)²) points of the square lattice nearest to the disc's centre, so a layer holds the disc's
        // area worth of fluid whatever its radius; consecutive layers form a regular lattice.
        // Ties at equal distance are broken by angle, so the layout is symmetric where the count allows.
        void UpdateDisc()
        {
            float radius = Mathf.Max(Radius, 0f);
            if (radius == discRadius)
                return;
            discRadius = radius;
            int n = Mathf.Max(1, Mathf.RoundToInt(Mathf.PI * radius * radius / (spacing * spacing)));
            int reach = Mathf.CeilToInt(Mathf.Sqrt(n)) + 1;
            var candidates = new System.Collections.Generic.List<Vector2Int>((2 * reach + 1) * (2 * reach + 1));
            for (int j = -reach; j <= reach; j++)
            for (int i = -reach; i <= reach; i++)
                candidates.Add(new Vector2Int(i, j));
            candidates.Sort((a, b) =>
            {
                int byDistance = a.sqrMagnitude.CompareTo(b.sqrMagnitude);
                return byDistance != 0 ? byDistance : Mathf.Atan2(a.y, a.x).CompareTo(Mathf.Atan2(b.y, b.x));
            });
            disc = new Vector2[n];
            layer = new Vector3[n];
            for (int k = 0; k < n; k++)
                disc[k] = (Vector2)candidates[k] * (LayerSpread * spacing);
        }
    }
}
