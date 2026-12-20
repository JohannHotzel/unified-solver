using System;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>Material of a rigid, soft or plastic body (Flex §5).</summary>
    [Serializable]
    public struct BodySettings
    {
        [Tooltip("Density in kg/m³. Every particle stands for one lattice cell of (2r)³, so the mass is the density " +
            "times the voxelized volume. Water is 1000, wood about 600, steel 7800.")]
        [Min(1e-3f)]
        public float density;

        [Tooltip("Rigid (compliance 0), soft or plastic.")]
        public ShapeMatchingProperties shapeMatching;

        public static BodySettings Default => new() { density = 1000f };

        internal void Validate()
        {
            if (!(density > 0f) || !float.IsFinite(density))
                throw new ArgumentOutOfRangeException(nameof(density), density, "density must be positive");
            shapeMatching.Validate();
        }
    }

    /// <summary>
    /// One body in a <see cref="SolverCore"/>: the particles of a <see cref="BodyShape"/> in a group of their own and
    /// a shape matching constraint that holds them together. Dispose removes everything again. Used by the
    /// <see cref="SolverBody"/> component; usable on its own from code and tests.
    /// </summary>
    public sealed class BodyInstance : IDisposable
    {
        readonly SolverCore core;
        bool disposed;

        /// <param name="position">Where the origin of the shape's rest space is placed, in solver space.</param>
        /// <param name="rotation">Orientation of the rest space in solver space.</param>
        /// <param name="velocity">Initial velocity of the centre of mass.</param>
        /// <param name="angularVelocity">Initial angular velocity in rad/s about the centre of mass.</param>
        /// <param name="hidden">Hide the particles from the particle renderer (the body is drawn as a mesh).</param>
        public BodyInstance(SolverCore core, BodyShape shape, Vector3 position, Quaternion rotation,
            BodySettings settings, Vector3 velocity = default, Vector3 angularVelocity = default, bool hidden = true)
        {
            this.core = core ?? throw new ArgumentNullException(nameof(core));
            Shape = shape ?? throw new ArgumentNullException(nameof(shape));
            settings.Validate();
            Settings = settings;
            float radius = core.Settings.particleRadius;
            if (Mathf.Abs(shape.ParticleRadius - radius) > 1e-3f * radius)
                throw new ArgumentException(
                    $"the shape was built for particle radius {shape.ParticleRadius}, the solver uses {radius}",
                    nameof(shape));

            int n = shape.Count;
            Slots = new int[n];
            if (!core.TryAllocateParticles(Slots))
                throw new InvalidOperationException($"the solver has no room for {n} body particles");

            try
            {
                Group = core.AllocateGroup();
                int phase = ParticlePhase.Make(Group, hidden ? ParticlePhase.Hidden : 0);
                float mass = settings.density * shape.CellVolume;
                Mass = mass * n;

                // Equal masses: the centre of mass is the mean rest position.
                Vector3 restCenter = Vector3.zero;
                foreach (Vector3 p in shape.Positions)
                    restCenter += p;
                restCenter /= n;
                Vector3 center = position + rotation * restCenter;

                var states = new ParticleState[n];
                var masses = new float[n];
                for (int i = 0; i < n; i++)
                {
                    Vector3 x = position + rotation * shape.Positions[i];
                    Vector3 v = velocity + Vector3.Cross(angularVelocity, x - center);
                    states[i] = new ParticleState(x, 1f / mass, phase) { velocity = v };
                    masses[i] = mass;
                }
                core.WriteParticles(Slots, states);
                Body = core.AddShapeMatching(Slots, shape.Positions, masses, shape.Sdf, settings.shapeMatching,
                    position, rotation);
            }
            catch
            {
                if (Group != 0)
                    core.FreeGroup(Group);
                core.FreeParticles(Slots);
                throw;
            }
        }

        public BodyShape Shape { get; }

        public BodySettings Settings { get; private set; }

        /// <summary>Particle slot of every shape particle.</summary>
        public int[] Slots { get; }

        /// <summary>Id of the shape matching constraint, for <see cref="SolverCore.ReadBodyState"/>.</summary>
        public int Body { get; }

        /// <summary>Particle group of this body alone.</summary>
        public int Group { get; }

        /// <summary>Total mass in kg.</summary>
        public float Mass { get; }

        /// <summary>Changes stiffness and plasticity while running; the density needs a new instance.</summary>
        public void SetShapeMatching(ShapeMatchingProperties properties)
        {
            core.SetShapeMatchingProperties(Body, properties);
            BodySettings s = Settings;
            s.shapeMatching = properties;
            Settings = s;
        }

        /// <summary>Reads the pose back from the GPU. Synchronous: for tests and tools.</summary>
        public BodyState ReadState() => core.ReadBodyState(Body);

        public void Dispose()
        {
            if (disposed)
                return;
            disposed = true;
            if (core.IsDisposed)
                return;

            core.RemoveShapeMatching(Body);
            core.FreeParticles(Slots);
            core.FreeGroup(Group);
        }
    }
}
