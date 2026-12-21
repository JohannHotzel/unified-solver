using System;
using System.Collections.Generic;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// Emits an open plume of gas that carries smoke (Flex §7.2.2) from a disc: gas particles in layers like
    /// <see cref="FluidEmitter"/>, the interior faster than a boundary of <see cref="BoundaryLayers"/> rings around it,
    /// and diffuse smoke particles in the interior, so the smoke leaves inside a sheath of gas. Gas particles are
    /// removed after <see cref="GasLifetime"/> (Flex: "after a pre-defined lifetime") and, with
    /// <see cref="FluidSettings.removeWithoutSmoke"/>, once no smoke is near them (Flex: "once they have no smoke
    /// particles within their kernel radius"); both keep the gas where the smoke is. Driven by simulated time; the
    /// <see cref="SolverGasEmitter"/> component calls <see cref="Advance"/> every frame.
    /// </summary>
    public sealed class GasEmitter : IDisposable
    {
        // As in FluidEmitter: layers 5 % wider than the rest spacing leave the stream slightly below rest density.
        const float LayerSpread = 1.05f;

        readonly SolverCore core;
        readonly float spacing;
        readonly System.Random random;
        readonly Queue<(double death, int[] slots)> alive = new();
        readonly double[] deathOf;   // death of the particle in each slot; a drained slot may hold a newer one
        DiffuseParticle[] smoke = Array.Empty<DiffuseParticle>();
        Vector2[] interior = Array.Empty<Vector2>();
        Vector2[] boundary = Array.Empty<Vector2>();
        Vector3[] layer = Array.Empty<Vector3>();
        float discRadius = -1f;
        int discBoundaryLayers = -1;
        float smokeRadius;           // radius of the disc the smoke leaves from
        float pendingInterior;       // gas column advanced since the last layer, in metres
        float pendingBoundary;
        float pendingSmoke;          // smoke particles due but not emitted yet
        double time;                 // simulated time seen by Advance

        public GasEmitter(SolverCore core, FluidSettings settings, int seed = 1)
        {
            this.core = core ?? throw new ArgumentNullException(nameof(core));
            if (!settings.gas)
                throw new ArgumentException("a gas emitter needs gas settings", nameof(settings));
            Gas = new FluidInstance(core, settings);
            deathOf = new double[core.ParticleCapacity];
            spacing = 2f * core.Settings.particleRadius;
            random = new System.Random(seed);
        }

        /// <summary>The emitted gas particles still in the solver.</summary>
        public FluidInstance Gas { get; }

        /// <summary>Exit speed of the interior gas in m/s along the disc's normal.</summary>
        public float InteriorSpeed { get; set; } = 1.5f;

        /// <summary>Exit speed of the boundary rings in m/s.</summary>
        public float BoundarySpeed { get; set; } = 1f;

        /// <summary>Radius of the disc in metres.</summary>
        public float Radius { get; set; } = 0.08f;

        /// <summary>Thickness of the boundary in particle spacings (Flex: 1-2 layers).</summary>
        public int BoundaryLayers { get; set; } = 2;

        /// <summary>Seconds after which an emitted gas particle is removed. 0: never.</summary>
        public float GasLifetime { get; set; } = 2.5f;

        /// <summary>Smoke particles emitted per second.</summary>
        public float SmokeRate { get; set; } = 30000f;

        /// <summary>Seconds a smoke particle lives.</summary>
        public float SmokeLifetime { get; set; } = 2.5f;

        /// <summary>Layers that could not be placed because the particle pool was full.</summary>
        public long SkippedLayers { get; private set; }

        /// <summary>Smoke particles emitted so far.</summary>
        public long SmokeEmitted { get; private set; }

        /// <summary>Gas particles per interior and per boundary layer for the current radius and boundary.</summary>
        public (int interior, int boundary) ParticlesPerLayer
        {
            get
            {
                UpdateDisc();
                return (interior.Length, boundary.Length);
            }
        }

        /// <summary>
        /// Emits what fell due during <paramref name="deltaTime"/> seconds of simulated time from a disc centred on
        /// <paramref name="position"/> whose normal (the stream direction) is <c>rotation · forward</c>, all in solver
        /// space, and removes gas older than <see cref="GasLifetime"/>. With <paramref name="emit"/> false only the
        /// time passes.
        /// </summary>
        public void Advance(float deltaTime, Vector3 position, Quaternion rotation, bool emit = true)
        {
            if (!(deltaTime > 0f) || !float.IsFinite(deltaTime))
                return;
            time += deltaTime;
            RemoveExpired();
            if (!emit)
                return;
            UpdateDisc();
            Vector3 direction = rotation * Vector3.forward;
            EmitLayers(interior, InteriorSpeed, ref pendingInterior, deltaTime, position, rotation, direction);
            EmitLayers(boundary, BoundarySpeed, ref pendingBoundary, deltaTime, position, rotation, direction);
            EmitSmoke(deltaTime, position, rotation, direction);
        }

        public void Dispose() => Gas.Dispose();

        void EmitLayers(Vector2[] points, float speed, ref float pending, float deltaTime, Vector3 position,
            Quaternion rotation, Vector3 direction)
        {
            if (points.Length == 0 || !(speed > 0f) || !float.IsFinite(speed))
                return;
            Vector3 velocity = direction * speed;
            pending += speed * deltaTime;
            while (pending >= spacing)
            {
                pending -= spacing;
                // This layer left the disc `pending / speed` seconds ago.
                Vector3 center = position + direction * pending;
                for (int i = 0; i < points.Length; i++)
                    layer[i] = center + rotation * new Vector3(points[i].x, points[i].y, 0f);
                var slots = new int[points.Length];
                if (!Gas.Add(layer.AsSpan(0, points.Length), velocity, slots))
                {
                    SkippedLayers++;
                    continue;
                }
                if (GasLifetime > 0f)
                {
                    double death = time - pending / speed + GasLifetime;
                    foreach (int slot in slots)
                        deathOf[slot] = death;
                    alive.Enqueue((death, slots));
                }
            }
        }

        // Smoke particles at random points of the interior disc, spread along the stream over the interval as if they
        // had left the disc continuously.
        void EmitSmoke(float deltaTime, Vector3 position, Quaternion rotation, Vector3 direction)
        {
            if (!(SmokeRate > 0f) || !(SmokeLifetime > 0f) || !float.IsFinite(SmokeRate))
                return;
            float speed = interior.Length > 0 ? InteriorSpeed : BoundarySpeed;
            pendingSmoke += SmokeRate * deltaTime;
            int count = (int)Math.Min(pendingSmoke, int.MaxValue);
            pendingSmoke -= count;
            if (count == 0)
                return;

            if (smoke.Length < count)
                smoke = new DiffuseParticle[Mathf.NextPowerOfTwo(count)];
            for (int i = 0; i < count; i++)
            {
                float age = (float)random.NextDouble() * deltaTime;
                float angle = (float)random.NextDouble() * 2f * Mathf.PI;
                float distance = smokeRadius * Mathf.Sqrt((float)random.NextDouble());
                var local = new Vector3(distance * Mathf.Cos(angle), distance * Mathf.Sin(angle), 0f);
                Vector3 p = position + rotation * local + direction * (speed * age);
                smoke[i] = new DiffuseParticle(p, direction * speed, SmokeLifetime, age);
            }
            core.EmitDiffuseParticles(smoke.AsSpan(0, count));
            SmokeEmitted += count;
        }

        // Removes the layers whose lifetime is over. A slot whose particle a drain or the smoke test took out may hold a
        // younger particle of this emitter by now: that one has a later death and stays.
        void RemoveExpired()
        {
            while (alive.Count > 0 && alive.Peek().death <= time)
            {
                (double death, int[] slots) = alive.Dequeue();
                int count = 0;
                foreach (int slot in slots)
                {
                    if (deathOf[slot] == death)
                        slots[count++] = slot;
                }
                Gas.Remove(slots.AsSpan(0, count));
            }
        }

        // The round(area / (2r)²) points of the square lattice nearest to the disc's centre, as in FluidEmitter. Those
        // within BoundaryLayers spacings of the rim form the boundary, the rest the interior.
        void UpdateDisc()
        {
            float radius = Mathf.Max(Radius, 0f);
            int layers = Mathf.Max(BoundaryLayers, 0);
            if (radius == discRadius && layers == discBoundaryLayers)
                return;
            discRadius = radius;
            discBoundaryLayers = layers;

            int n = Mathf.Max(1, Mathf.RoundToInt(Mathf.PI * radius * radius / (spacing * spacing)));
            int reach = Mathf.CeilToInt(Mathf.Sqrt(n)) + 1;
            var candidates = new List<Vector2Int>((2 * reach + 1) * (2 * reach + 1));
            for (int j = -reach; j <= reach; j++)
            for (int i = -reach; i <= reach; i++)
                candidates.Add(new Vector2Int(i, j));
            candidates.Sort((a, b) =>
            {
                int byDistance = a.sqrMagnitude.CompareTo(b.sqrMagnitude);
                return byDistance != 0 ? byDistance : Mathf.Atan2(a.y, a.x).CompareTo(Mathf.Atan2(b.y, b.x));
            });

            float step = LayerSpread * spacing;
            float rim = candidates[n - 1].magnitude;   // in lattice steps
            var inner = new List<Vector2>();
            var outer = new List<Vector2>();
            for (int k = 0; k < n; k++)
            {
                Vector2 p = (Vector2)candidates[k] * step;
                if (candidates[k].magnitude <= rim - layers)
                    inner.Add(p);
                else
                    outer.Add(p);
            }
            interior = inner.ToArray();
            boundary = outer.ToArray();
            layer = new Vector3[n];
            // Smoke leaves from the interior: up to half a spacing beyond its outermost particles.
            smokeRadius = interior.Length > 0 ? (rim - layers + 0.5f) * step : 0.5f * step;
        }
    }

    /// <summary>
    /// Emits smoke as diffuse particles at random points of a box (Flex §7.2.1: smoke injected into the domain, which
    /// the gas then carries). Driven by simulated time: <see cref="SolverGasHeater"/> calls <see cref="Advance"/>
    /// every frame.
    /// </summary>
    public sealed class SmokeSource
    {
        readonly SolverCore core;
        readonly System.Random random;
        DiffuseParticle[] smoke = Array.Empty<DiffuseParticle>();
        float pending;

        public SmokeSource(SolverCore core, int seed = 1)
        {
            this.core = core ?? throw new ArgumentNullException(nameof(core));
            random = new System.Random(seed);
        }

        /// <summary>Smoke particles per second.</summary>
        public float Rate { get; set; } = 10000f;

        /// <summary>Seconds a smoke particle lives.</summary>
        public float Lifetime { get; set; } = 10f;

        /// <summary>Smoke particles emitted so far.</summary>
        public long Emitted { get; private set; }

        /// <summary>
        /// Emits the particles due during <paramref name="deltaTime"/> seconds in the box at <paramref name="center"/>
        /// with half size <paramref name="halfExtents"/> and <paramref name="rotation"/>, in solver space. They start at
        /// rest: the gas around them sets their velocity in the next step.
        /// </summary>
        public void Advance(float deltaTime, Vector3 center, Vector3 halfExtents, Quaternion rotation)
        {
            if (!(deltaTime > 0f) || !float.IsFinite(deltaTime) || !(Rate > 0f) || !float.IsFinite(Rate) ||
                !(Lifetime > 0f))
                return;
            pending += Rate * deltaTime;
            int count = (int)Math.Min(pending, int.MaxValue);
            pending -= count;
            if (count == 0)
                return;

            if (smoke.Length < count)
                smoke = new DiffuseParticle[Mathf.NextPowerOfTwo(count)];
            for (int i = 0; i < count; i++)
            {
                var local = new Vector3(
                    halfExtents.x * (2f * (float)random.NextDouble() - 1f),
                    halfExtents.y * (2f * (float)random.NextDouble() - 1f),
                    halfExtents.z * (2f * (float)random.NextDouble() - 1f));
                float age = (float)random.NextDouble() * deltaTime;
                smoke[i] = new DiffuseParticle(center + rotation * local, Vector3.zero, Lifetime, age);
            }
            core.EmitDiffuseParticles(smoke.AsSpan(0, count));
            Emitted += count;
        }
    }
}
