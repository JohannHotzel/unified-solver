using System;
using System.Collections.Generic;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>Material of a fluid (Flex §7). Viscosity, surface tension and the other fluid forces are global
    /// solver settings (<see cref="SolverSettings"/>).</summary>
    [Serializable]
    public struct FluidSettings
    {
        [Tooltip("Density in kg/m³. Every particle stands for one cell of (2r)³ at rest, so its mass is the density " +
            "times (2r)³, as for bodies: a body of the same density floats neutrally. Water is 1000. Fluids of " +
            "different densities layer and sink into each other (Flex §7.1.1).")]
        [Min(1e-3f)]
        public float density;

        [Tooltip("Particle group (Flex §3). Particles of one group form one fluid: they merge, and surface tension " +
            "acts between them. Different groups are immiscible phases that still share the density (Flex §7.1). " +
            "Use a group no cloth, rope or body uses: particles of one group only interact if both are fluid.")]
        [Range(0, ParticlePhase.GroupMask)]
        public int group;

        [Tooltip("Gas (Flex §7.2): the fluid fills space without a liquid surface. Its gravity scales with its " +
            "temperature (Gas Buoyancy in the solver settings), it feels drag against the air at free surfaces, " +
            "baroclinic turbulence and its own cohesion. It is drawn by the smoke it carries, not as a liquid.")]
        public bool gas;

        [Tooltip("Temperature of new gas particles, 0 (cold: weightless) to 1 (hot: rises). Heaters raise it, " +
            "the solver's Gas Cooling lowers it. Ignored for liquids.")]
        [Range(0f, 1f)]
        public float temperature;

        [Tooltip("Gas only: a gas particle near which no smoke (diffuse) particle came, within the kernel radius, " +
            "during a simulated frame leaves the simulation as if it entered a drain (Flex §7.2.2), so an open plume " +
            "has gas only where its smoke is. Needs smoke dense enough to reach every gas particle. Leave off for " +
            "gas that fills a closed room.")]
        public bool removeWithoutSmoke;

        public static FluidSettings Default => new() { density = 1000f, group = 3 };

        /// <summary>Hot gas of the density of air, emitted at temperature 1.</summary>
        public static FluidSettings Smoke => new() { density = 1.2f, group = 4, gas = true, temperature = 1f };

        internal void Validate()
        {
            if (!(density > 0f) || !float.IsFinite(density))
                throw new ArgumentOutOfRangeException(nameof(density), density, "density must be positive");
            if (group < 0 || group > ParticlePhase.GroupMask)
                throw new ArgumentOutOfRangeException(nameof(group), group, "group out of range");
            if (!(temperature >= 0f && temperature <= 1f))
                throw new ArgumentOutOfRangeException(nameof(temperature), temperature, "temperature must be in [0, 1]");
        }
    }

    /// <summary>
    /// Fluid particles in a <see cref="SolverCore"/> that belong together: a body of water or gas, or what an emitter
    /// released. Particles are added in batches and removed again by drains (<see cref="SolverCore.ParticlesDrained"/>),
    /// which this class handles for its own particles, or by <see cref="Remove"/>. Dispose frees all of them. Used by
    /// the <see cref="SolverFluid"/>, <see cref="SolverFluidEmitter"/> and <see cref="SolverGasEmitter"/> components;
    /// usable on its own from code and tests.
    /// </summary>
    public sealed class FluidInstance : IDisposable
    {
        readonly SolverCore core;
        readonly List<int> slots = new();
        readonly Dictionary<int, int> indexOfSlot = new();
        readonly List<int> taken = new();
        bool disposed;

        public FluidInstance(SolverCore core, FluidSettings settings)
        {
            this.core = core ?? throw new ArgumentNullException(nameof(core));
            settings.Validate();
            Settings = settings;
            float spacing = 2f * core.Settings.particleRadius;
            ParticleMass = settings.density * spacing * spacing * spacing;
            Phase = ParticlePhase.Make(settings.group, ParticlePhase.Fluid | (settings.gas ? ParticlePhase.Gas : 0) |
                (settings.gas && settings.removeWithoutSmoke ? ParticlePhase.NeedsSmoke : 0));
            core.ParticlesDrained += OnParticlesDrained;
        }

        public FluidSettings Settings { get; }

        /// <summary>Mass of every particle in kg: density times (2r)³.</summary>
        public float ParticleMass { get; }

        public int Phase { get; }

        /// <summary>Slots of the particles that are still in the solver, in no particular order.</summary>
        public IReadOnlyList<int> Slots => slots;

        public int Count => slots.Count;

        /// <summary>Particles added so far, drained ones included.</summary>
        public long AddedCount { get; private set; }

        /// <summary>Particles removed by drains so far.</summary>
        public long DrainedCount { get; private set; }

        /// <summary>Particles removed by <see cref="Remove"/> so far.</summary>
        public long RemovedCount { get; private set; }

        /// <summary>Raised after drained particles of this instance were freed, with how many.</summary>
        public event Action<int> Drained;

        /// <summary>
        /// Adds particles at <paramref name="positions"/> (solver space) moving with <paramref name="velocity"/>; gas at
        /// the temperature of the settings. Adds all or none: returns false if the particle pool has no room for all of
        /// them.
        /// </summary>
        public bool Add(ReadOnlySpan<Vector3> positions, Vector3 velocity) =>
            Add(positions, velocity, positions.Length == 0 ? Span<int>.Empty : new int[positions.Length]);

        /// <summary>
        /// <see cref="Add(ReadOnlySpan{Vector3}, Vector3)"/> that also writes the slots of the new particles to
        /// <paramref name="addedSlots"/>, which must be as long as <paramref name="positions"/>.
        /// </summary>
        public bool Add(ReadOnlySpan<Vector3> positions, Vector3 velocity, Span<int> addedSlots)
        {
            ThrowIfDisposed();
            int n = positions.Length;
            if (addedSlots.Length != n)
                throw new ArgumentException("addedSlots must be as long as positions", nameof(addedSlots));
            if (n == 0)
                return true;
            if (!core.TryAllocateParticles(addedSlots))
                return false;

            var states = new ParticleState[n];
            float inverseMass = 1f / ParticleMass;
            for (int i = 0; i < n; i++)
                states[i] = new ParticleState(positions[i], inverseMass, Phase) { velocity = velocity };
            try
            {
                core.WriteParticles(addedSlots, states);
                if (Settings.gas && Settings.temperature > 0f)
                    core.SetGasTemperatures(addedSlots, Settings.temperature);
            }
            catch
            {
                core.FreeParticles(addedSlots);
                throw;
            }

            foreach (int slot in addedSlots)
            {
                indexOfSlot[slot] = slots.Count;
                slots.Add(slot);
            }
            AddedCount += n;
            return true;
        }

        /// <summary>
        /// Frees those of <paramref name="toRemove"/> that are particles of this instance; others, for example ones a
        /// drain took already, are skipped. Returns how many were removed.
        /// </summary>
        public int Remove(ReadOnlySpan<int> toRemove)
        {
            ThrowIfDisposed();
            int removed = TakeOwn(toRemove);
            if (removed == 0)
                return 0;
            core.FreeParticles(taken.ToArray());
            RemovedCount += removed;
            return removed;
        }

        public void Dispose()
        {
            if (disposed)
                return;
            disposed = true;
            core.ParticlesDrained -= OnParticlesDrained;
            if (core.IsDisposed || slots.Count == 0)
                return;
            core.FreeParticles(slots.ToArray());
            slots.Clear();
            indexOfSlot.Clear();
        }

        // Frees the drained particles that are ours.
        void OnParticlesDrained(IReadOnlyList<int> drained)
        {
            taken.Clear();
            foreach (int slot in drained)
                TakeOwn(slot);
            if (taken.Count == 0)
                return;
            core.FreeParticles(taken.ToArray());
            DrainedCount += taken.Count;
            Drained?.Invoke(taken.Count);
        }

        // Takes the given slots that are ours out of the list into taken and returns how many.
        int TakeOwn(ReadOnlySpan<int> candidates)
        {
            taken.Clear();
            foreach (int slot in candidates)
                TakeOwn(slot);
            return taken.Count;
        }

        void TakeOwn(int slot)
        {
            if (!indexOfSlot.TryGetValue(slot, out int index))
                return;
            int last = slots[^1];
            slots[index] = last;
            indexOfSlot[last] = index;
            slots.RemoveAt(slots.Count - 1);
            indexOfSlot.Remove(slot);
            taken.Add(slot);
        }

        void ThrowIfDisposed()
        {
            if (disposed)
                throw new ObjectDisposedException(nameof(FluidInstance));
        }
    }

    /// <summary>Particle positions for fluid volumes: whole particles on the cubic lattice of spacing 2r.</summary>
    public static class FluidShapes
    {
        /// <summary>A box centred on <paramref name="center"/>, see <see cref="BodyShape.Box"/>.</summary>
        public static Vector3[] Box(Vector3 center, Quaternion rotation, Vector3 size, float particleRadius) =>
            Place(BodyShape.Box(size, particleRadius).Positions, center, rotation);

        /// <summary>A ball of radius <paramref name="radius"/> (outer particle surfaces) around the centre.</summary>
        public static Vector3[] Sphere(Vector3 center, float radius, float particleRadius)
        {
            if (!(radius > particleRadius))
                throw new ArgumentOutOfRangeException(nameof(radius), radius, "radius must exceed the particle radius");
            var bounds = new Bounds(Vector3.zero, Vector3.one * (2f * radius));
            float inner = radius - particleRadius;
            BodyShape ball = BodyShape.FromSignedDistance(p => p.magnitude - inner - 1e-4f * particleRadius, bounds,
                particleRadius);
            return Place(ball.Positions, center, Quaternion.identity);
        }

        /// <summary>The inside of a baked distance field, scaled uniformly (see <see cref="BodyShape.FromSdf"/>).</summary>
        public static Vector3[] FromSdf(SolverSdf sdf, Vector3 position, Quaternion rotation, float scale,
            float particleRadius) =>
            Place(BodyShape.FromSdf(sdf, particleRadius, scale).Positions, position, rotation);

        static Vector3[] Place(Vector3[] local, Vector3 position, Quaternion rotation)
        {
            var result = new Vector3[local.Length];
            for (int i = 0; i < local.Length; i++)
                result[i] = position + rotation * local[i];
            return result;
        }
    }
}
