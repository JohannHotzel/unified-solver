using System;
using System.Collections.Generic;
using System.Linq;
using NUnit.Framework;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Dragging with a bounded force (SolverCore.Grab, Grab.compute), at the time step of the samples, 0.02 s. The bounds
    /// are derived in the comments before the first run.
    /// </summary>
    public class GrabTests
    {
        const float G = 9.81f;
        const float R = 0.025f;
        const float Dt = 0.02f;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        static SolverSettings Settings(int substeps = 10, int iterations = 4, bool gravity = true) => new()
        {
            timeStep = Dt,
            substeps = substeps,
            iterations = iterations,
            maxParticles = 4096,
            maxDiffuseParticles = 0,
            particleRadius = R,
            gravity = gravity ? new Vector3(0f, -G, 0f) : Vector3.zero,
            groundPlane = gravity,
        };

        static BodyInstance Box(SolverCore core, Vector3 position, float density = 1000f)
        {
            BodySettings material = BodySettings.Default;
            material.density = density;
            return new BodyInstance(core, BodyShape.Box(Vector3.one * 0.2f, R), position, Quaternion.identity, material);
        }

        static ParticleState[] Read(SolverCore core, IReadOnlyList<int> slots)
        {
            var all = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(all);
            return slots.Select(s => all[s]).ToArray();
        }

        // A box of 8 kg on the ground is lifted at a corner particle. In balance the hand cancels gravity in every
        // substep and the rest of its velocity change is d / tau, so the distance d to the target decays to zero: 1 mm
        // is generous. The box then swings about the corner; the damping of 2/s takes the swing down by e^-6 in 6 s,
        // from at most sqrt(2 g 0.35 m) = 2.6 m/s to below 0.01 m/s; 0.05 m/s allows for a slower mode.
        [TestCase(10)]
        [TestCase(6)]   // sample 10
        public void RigidBody_IsLiftedAtACornerAndHangsStill(int substeps)
        {
            using var core = new SolverCore(Settings(substeps));
            BodyInstance box = Box(core, new Vector3(0f, 0.1f, 0f));
            core.Step();
            ParticleState[] before = Read(core, box.Slots);
            int corner = Enumerable.Range(0, before.Length)
                .OrderByDescending(i => Vector3.Dot(before[i].position, new Vector3(1f, 1.1f, 1.2f))).First();
            Vector3 point = core.Grab(box.Slots[corner], GrabSettings.Default);
            Assert.That(Vector3.Distance(point, before[corner].position), Is.LessThan(1e-6f));
            Vector3 target = point + new Vector3(0.5f, 1f, 0f);
            core.GrabTarget = target;
            for (int i = 0; i < 300; i++)
                core.Step();

            ParticleState[] after = Read(core, box.Slots);
            Assert.That(Vector3.Distance(after[corner].position, target), Is.LessThan(1e-3f), "distance to the target");
            Assert.That(after.Max(p => p.velocity.magnitude), Is.LessThan(0.05f), "speed");
            Vector3 center = after.Aggregate(Vector3.zero, (sum, p) => sum + p.position) / after.Length;
            Assert.That(center.y, Is.LessThan(target.y - 0.1f), "the centre of mass hangs below the held corner");
            for (int i = 0; i < after.Length; i++)
            {
                float rest = Vector3.Distance(before[i].position, before[corner].position);
                float now = Vector3.Distance(after[i].position, after[corner].position);
                Assert.That(now, Is.EqualTo(rest).Within(1e-3f), $"distance of particle {i} to the held one");
            }
        }

        // The hand's force is mass x maxAcceleration, wherever it holds the body, so the centre of mass cannot gain more
        // than a dt per step, and the held point keeps to the speed limit.
        [Test]
        public void Force_IsBoundedByTheMassOfTheHeldBody()
        {
            using var core = new SolverCore(Settings(gravity: false));
            BodyInstance box = Box(core, Vector3.zero, 3000f);
            core.Step();
            GrabSettings hand = GrabSettings.Default;
            hand.damping = 0f;
            hand.maxAcceleration = 20f;
            hand.maxSpeed = 3f;
            core.Grab(box.Slots[0], hand);
            core.GrabTarget = new Vector3(100f, 0f, 0f);
            Vector3 last = Vector3.zero;
            float peakGain = 0f;
            for (int i = 0; i < 50; i++)
            {
                core.Step();
                ParticleState[] states = Read(core, box.Slots);
                Vector3 velocity = states.Aggregate(Vector3.zero, (sum, p) => sum + p.velocity) / states.Length;
                peakGain = Mathf.Max(peakGain, (velocity - last).magnitude);
                last = velocity;
                Assert.That(states[0].velocity.magnitude, Is.LessThan(hand.maxSpeed * 1.02f), $"held point, step {i}");
            }
            Assert.That(peakGain, Is.LessThan(hand.maxAcceleration * Dt * 1.01f));
            Assert.That(peakGain, Is.GreaterThan(hand.maxAcceleration * Dt * 0.5f), "the hand uses its force");
        }

        // Let go in free flight, a body keeps its momentum.
        [Test]
        public void Release_KeepsTheVelocity()
        {
            using var core = new SolverCore(Settings(gravity: false));
            BodyInstance box = Box(core, Vector3.zero);
            core.Step();
            core.Grab(box.Slots[20], GrabSettings.Default);
            core.GrabTarget = new Vector3(5f, 0f, 0f);
            for (int i = 0; i < 20; i++)
                core.Step();
            core.ReleaseGrab();
            Assert.That(core.IsGrabbing, Is.False);
            Vector3 Momentum() => Read(core, box.Slots).Aggregate(Vector3.zero, (sum, p) => sum + p.velocity) / 64f;
            Vector3 thrown = Momentum();
            Assert.That(thrown.magnitude, Is.GreaterThan(2f));
            for (int i = 0; i < 25; i++)
                core.Step();
            Assert.That(Vector3.Distance(Momentum(), thrown), Is.LessThan(1e-3f * thrown.magnitude));
        }

        // A cloth of 75 g pinned at one edge is pulled at the opposite one far beyond its length, then let go. The hand
        // pulls with 0.075 kg x 50 m/s^2 = 3.75 N. An inextensible edge under a force F still stretches by F h^2 / m in
        // a substep, 2 cm for the whole force on one particle of 0.75 g; at least 8 edges leave the held patch, so
        // about 2.5 mm or 5 % of an edge. 20 % allows for an uneven share. Nothing may move faster than twice the
        // speed limit of the hand, also after it let go.
        [TestCase(10)]
        [TestCase(6)]
        public void PinnedCloth_PulledTautStaysWholeAndComesBack(int substeps)
        {
            using var core = new SolverCore(Settings(substeps));
            ClothTopology topology = ClothTopology.FromMesh(ClothMeshes.Grid(0.5f, 0.5f, 10, 10));
            ClothSettings material = ClothSettings.Default;
            material.arealDensity = 0.3f;
            int[] pinned = Enumerable.Range(0, topology.ParticleCount)
                .Where(p => topology.Positions[p].x < -0.24f).ToArray();
            using var cloth = new ClothInstance(core, topology, Matrix4x4.Translate(new Vector3(0f, 1.5f, 0f)), material,
                pinned);
            core.Step();
            int held = Enumerable.Range(0, topology.ParticleCount)
                .OrderBy(p => Vector3.Distance(topology.Positions[p], new Vector3(0.25f, 0f, 0f))).First();
            core.Grab(cloth.Slots[held], GrabSettings.Default);
            core.GrabTarget = new Vector3(3f, 2f, 0.5f);

            float peakSpeed = 0f;
            for (int i = 0; i < 200; i++)
            {
                if (i == 100)
                {
                    float peakStretch = Stretch(Read(core, cloth.Slots));
                    TestContext.WriteLine($"stretch while pulled {peakStretch:P1}");
                    Assert.That(peakStretch, Is.LessThan(0.2f), "stretch while pulled");
                    core.ReleaseGrab();
                }
                core.Step();
                peakSpeed = Mathf.Max(peakSpeed, Read(core, cloth.Slots).Max(p => p.velocity.magnitude));
            }
            TestContext.WriteLine($"peak speed {peakSpeed:F2} m/s");
            Assert.That(peakSpeed, Is.LessThan(2f * GrabSettings.Default.maxSpeed));
            Assert.That(Stretch(Read(core, cloth.Slots)), Is.LessThan(0.05f), "stretch after the release");

            float Stretch(ParticleState[] states)
            {
                float worst = 0f;
                foreach (Vector2Int edge in topology.Edges)
                {
                    float rest = Vector3.Distance(topology.Positions[edge.x], topology.Positions[edge.y]);
                    float now = Vector3.Distance(states[edge.x].position, states[edge.y].position);
                    worst = Mathf.Max(worst, now / rest - 1f);
                }
                return worst;
            }
        }

        // A handful of a block of grains is lifted out by 0.5 m. All of it takes on the mean velocity at 30/s, so it stays
        // together: no grain ends up farther from the hand than the 6 r of the handful plus one grain. The grains left
        // behind are not carried along.
        [Test]
        public void Grains_AreLiftedAsAHandful()
        {
            using var core = new SolverCore(Settings(20, 1));
            var positions = new List<Vector3>();
            for (int y = 0; y < 8; y++)
            for (int z = 0; z < 12; z++)
            for (int x = 0; x < 12; x++)
                positions.Add(new Vector3((x - 5.5f) * 2.05f * R, R + y * 2.01f * R, (z - 5.5f) * 2.05f * R));
            int[] slots = SolverTestUtility.Allocate(core, positions.Count);
            core.WriteParticles(slots, positions
                .Select(p => new ParticleState(p, 5f, ParticlePhase.Make(0, ParticlePhase.SelfCollide))).ToArray());
            core.Step();
            Assert.That(core.TryPickParticle(new Ray(new Vector3(0.01f, 2f, 0.01f), Vector3.down), out int picked,
                out Vector3 position), Is.True);
            Assert.That(position.y, Is.GreaterThan(0.3f), "the ray meets the top layer first");
            Vector3 point = core.Grab(picked, GrabSettings.Default);
            ParticleState[] start = Read(core, slots);
            int[] held = Enumerable.Range(0, slots.Length)
                .Where(i => Vector3.Distance(start[i].position, position) <= 6f * R).ToArray();
            core.GrabTarget = point + 0.5f * Vector3.up;
            for (int i = 0; i < 75; i++)
                core.Step();

            ParticleState[] end = Read(core, slots);
            Vector3 mean = held.Aggregate(Vector3.zero, (sum, i) => sum + end[i].position) / held.Length;
            Assert.That(Vector3.Distance(mean, core.GrabTarget), Is.LessThan(0.01f));
            Assert.That(held.Max(i => Vector3.Distance(end[i].position, mean)), Is.LessThan(8f * R));
            Assert.That(Enumerable.Range(0, slots.Length).Except(held).Max(i => end[i].position.y), Is.LessThan(0.5f));
        }

        // Fluid hides solids from the eye but not from the hand: the ray takes the box behind the water, the water only
        // where nothing solid is behind it, and never gas or kinematic particles.
        [Test]
        public void Pick_PrefersSolidsOverFluidAndIgnoresGasAndKinematicParticles()
        {
            using var core = new SolverCore(Settings(gravity: false));
            int[] slots = SolverTestUtility.Allocate(core, 5);
            ParticleState At(float x, float y, float inverseMass, int phase) =>
                new(new Vector3(x, y, 0f), inverseMass, phase);
            int water = ParticlePhase.Make(3, ParticlePhase.Fluid);
            core.WriteParticles(slots, new[]
            {
                At(0f, 2.0f, 1f, ParticlePhase.Make(4, ParticlePhase.Fluid | ParticlePhase.Gas)),
                At(0f, 1.5f, 0f, ParticlePhase.Make(5)),
                At(0f, 1.0f, 1f, water),
                At(0f, 0.5f, 1f, ParticlePhase.Make(6)),
                At(1f, 1.0f, 1f, water),
            });
            Assert.That(core.TryPickParticle(new Ray(new Vector3(0f, 3f, 0f), Vector3.down), out int slot, out _), Is.True);
            Assert.That(slot, Is.EqualTo(slots[3]));
            Assert.That(core.TryPickParticle(new Ray(new Vector3(1f, 3f, 0f), Vector3.down), out slot, out _), Is.True);
            Assert.That(slot, Is.EqualTo(slots[4]));
            Assert.That(core.TryPickParticle(new Ray(new Vector3(2f, 3f, 0f), Vector3.down), out _, out _), Is.False);
            Assert.Throws<ArgumentException>(() => core.Grab(slots[1], GrabSettings.Default));
        }

        [Test]
        public void RemovingTheHeldObject_LetsGo()
        {
            using var core = new SolverCore(Settings());
            BodyInstance box = Box(core, new Vector3(0f, 0.5f, 0f));
            core.Step();
            core.Grab(box.Slots[0], GrabSettings.Default);
            core.Step();
            Assert.That(core.IsGrabbing, Is.True);
            box.Dispose();
            Assert.That(core.IsGrabbing, Is.False);
            core.Step();
        }
    }
}
