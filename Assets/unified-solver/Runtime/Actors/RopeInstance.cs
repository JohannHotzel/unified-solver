using System;
using System.Collections.Generic;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>Material and behaviour of a rope (Flex §8).</summary>
    [Serializable]
    public struct RopeSettings
    {
        [Tooltip("Mass per length in kg/m. A 10 mm climbing rope is about 0.065.")]
        [Min(1e-4f)]
        public float massPerLength;

        [Tooltip("Compliance of the links in m/N (XPBD). 0 is inextensible.")]
        [Min(0f)]
        public float stretchCompliance;

        [Tooltip("Compliance of the strut across every second particle in m/N, which only pushes. Higher bends " +
            "more easily. Bending links of length l by an angle θ compresses the strut by about l θ² / 4, so " +
            "compare l θ² / (4 α) with a particle's weight: for 5 g particles 5 cm apart, 0.2 is limp, 0.01 wiry.")]
        [Min(0f)]
        public float bendCompliance;

        [Tooltip("Damping β of stretch and bending in N·s/m (XPBD Eq. 26); acts only with non-zero compliance.")]
        [Min(0f)]
        public float damping;

        [Tooltip("Force in N at which a link breaks; 0 never. The rope then falls apart into two pieces.")]
        [Min(0f)]
        public float breakForce;

        [Tooltip("Particles of the rope collide with each other (except neighbours along the rope).")]
        public bool selfCollision;

        [Tooltip("Particle group (Flex §3). Give every rope its own group.")]
        [Range(0, ParticlePhase.GroupMask)]
        public int group;

        public static RopeSettings Default => new()
        {
            massPerLength = 0.1f,
            stretchCompliance = 0f,
            bendCompliance = 0.2f,
            damping = 0f,
            breakForce = 0f,
            selfCollision = false,
            group = 2,
        };
    }

    /// <summary>
    /// One rope in a <see cref="SolverCore"/>: a chain of particles along a polyline with a stretch constraint per
    /// link and a bending constraint across every second particle (Flex §8). The bending constraints are struts:
    /// they only push, so they resist bending but never carry the rope's tension. Links can break; the pieces then
    /// separate at once, and the struts across the broken link are removed once the break has been read back.
    /// All links of a rope form one break group, so it breaks at one place at a time. Dispose removes everything.
    /// Used by the <see cref="SolverRope"/> component; usable on its own from code and tests.
    /// </summary>
    public sealed class RopeInstance : IDisposable
    {
        readonly SolverCore core;
        readonly int[] linkIds;
        readonly int[] bendIds;          // bend i spans particles i and i + 2, i.e. links i and i + 1
        readonly Dictionary<int, int> linkOfId = new();
        readonly List<int> brokenScratch = new();
        readonly int phase;
        readonly bool pinStart;
        readonly bool pinEnd;
        bool disposed;

        /// <param name="points">Particle positions in solver space, at least two.</param>
        /// <param name="endMass">Extra mass in kg at the last particle, for example a weight.</param>
        public RopeInstance(SolverCore core, IReadOnlyList<Vector3> points, RopeSettings settings, float endMass = 0f,
            bool pinStart = true, bool pinEnd = false)
        {
            this.core = core ?? throw new ArgumentNullException(nameof(core));
            if (points == null || points.Count < 2)
                throw new ArgumentException("a rope needs at least two points", nameof(points));
            if (!(settings.massPerLength > 0f) || !(endMass >= 0f))
                throw new ArgumentException("mass per length must be positive and the end mass non-negative");

            int n = points.Count;
            Slots = new int[n];
            if (!core.TryAllocateParticles(Slots))
                throw new InvalidOperationException($"the solver has no room for {n} rope particles");
            RestPositions = new Vector3[n];
            for (int i = 0; i < n; i++)
                RestPositions[i] = points[i];

            // Lumped masses: half of each adjacent link.
            var masses = new float[n];
            for (int i = 0; i < n - 1; i++)
            {
                float half = 0.5f * settings.massPerLength * Vector3.Distance(points[i], points[i + 1]);
                masses[i] += half;
                masses[i + 1] += half;
            }
            masses[n - 1] += endMass;

            this.pinStart = pinStart;
            this.pinEnd = pinEnd;
            phase = ParticlePhase.Make(settings.group,
                ParticlePhase.Hidden | (settings.selfCollision ? ParticlePhase.SelfCollide : 0));
            var states = new ParticleState[n];
            for (int i = 0; i < n; i++)
            {
                bool pinned = (i == 0 && pinStart) || (i == n - 1 && pinEnd);
                states[i] = new ParticleState(points[i], pinned ? 0f : 1f / Mathf.Max(masses[i], 1e-6f), phase);
            }
            core.WriteParticles(Slots, states);
            core.SetRestPositions(Slots, RestPositions);

            var links = new DistanceConstraint[n - 1];
            for (int i = 0; i < n - 1; i++)
            {
                links[i] = new DistanceConstraint(Slots[i], Slots[i + 1], Vector3.Distance(points[i], points[i + 1]),
                    settings.stretchCompliance, settings.damping)
                {
                    breakForce = settings.breakForce,
                    breakGroup = Slots[0] + 1,   // the rope breaks at one place at a time
                };
            }
            linkIds = new int[n - 1];
            core.AddDistanceConstraints(links, linkIds);
            for (int i = 0; i < linkIds.Length; i++)
                linkOfId[linkIds[i]] = i;

            var bends = new DistanceConstraint[Math.Max(n - 2, 0)];
            for (int i = 0; i < bends.Length; i++)
            {
                bends[i] = DistanceConstraint.Strut(Slots[i], Slots[i + 2], Vector3.Distance(points[i], points[i + 2]),
                    settings.bendCompliance, settings.damping);
            }
            bendIds = new int[bends.Length];
            core.AddDistanceConstraints(bends, bendIds);

            IsLinkIntact = new bool[n - 1];
            for (int i = 0; i < n - 1; i++)
                IsLinkIntact[i] = true;
            if (settings.breakForce > 0f)
                core.DistanceConstraintsBroken += OnConstraintsBroken;
        }

        /// <summary>Particle slot of every rope particle, from the start to the end.</summary>
        public int[] Slots { get; }

        /// <summary>Rest positions in solver space.</summary>
        public Vector3[] RestPositions { get; }

        /// <summary>Per link (particle i to i + 1): whether it is still intact.</summary>
        public bool[] IsLinkIntact { get; }

        /// <summary>Raised with the indices of links that broke (link i joins particles i and i + 1).</summary>
        public event Action<IReadOnlyList<int>> LinksBroken;

        /// <summary>
        /// Moves the pinned ends to new positions in solver space, for example when the object holding the rope
        /// moved. They jump there at zero velocity and the rope follows, so move in small steps.
        /// </summary>
        public void MovePins(Vector3 start, Vector3 end)
        {
            if (disposed || core.IsDisposed || !(pinStart || pinEnd))
                return;
            int count = (pinStart ? 1 : 0) + (pinEnd ? 1 : 0);
            var slots = new int[count];
            var states = new ParticleState[count];
            int k = 0;
            if (pinStart)
            {
                slots[k] = Slots[0];
                states[k++] = new ParticleState(start, 0f, phase);
            }
            if (pinEnd)
            {
                slots[k] = Slots[^1];
                states[k] = new ParticleState(end, 0f, phase);
            }
            core.WriteParticles(slots, states);
        }

        public void Dispose()
        {
            if (disposed)
                return;
            disposed = true;
            if (core.IsDisposed)
                return;

            core.DistanceConstraintsBroken -= OnConstraintsBroken;
            var ids = new List<int>(linkIds.Length + bendIds.Length);
            for (int i = 0; i < linkIds.Length; i++)
            {
                if (IsLinkIntact[i])
                    ids.Add(linkIds[i]);
            }
            foreach (int id in bendIds)
            {
                if (id >= 0)
                    ids.Add(id);
            }
            core.RemoveDistanceConstraints(ids.ToArray());
            core.FreeParticles(Slots);
        }

        void OnConstraintsBroken(IReadOnlyList<int> ids)
        {
            brokenScratch.Clear();
            var bendsToRemove = new List<int>();
            foreach (int id in ids)
            {
                if (!linkOfId.TryGetValue(id, out int link) || !IsLinkIntact[link])
                    continue;
                IsLinkIntact[link] = false;
                linkOfId.Remove(id);
                brokenScratch.Add(link);

                // The bending constraints across the link would still hold the pieces together.
                for (int bend = link - 1; bend <= link; bend++)
                {
                    if (bend >= 0 && bend < bendIds.Length && bendIds[bend] >= 0)
                    {
                        bendsToRemove.Add(bendIds[bend]);
                        bendIds[bend] = -1;
                    }
                }
            }

            if (bendsToRemove.Count > 0)
                core.RemoveDistanceConstraints(bendsToRemove.ToArray());
            if (brokenScratch.Count > 0)
                LinksBroken?.Invoke(brokenScratch);
        }
    }
}
