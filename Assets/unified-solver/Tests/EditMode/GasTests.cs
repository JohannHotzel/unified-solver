using System;
using System.Collections.Generic;
using NUnit.Framework;
using UnityEngine;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Unit tests of phase 8 (gas and diffuse particles, Flex §7.2): buoyancy, cooling, heaters, drag (Eq. 29), the
    /// advection of diffuse particles (Eq. 28) and baroclinic turbulence (Eq. 30-32), each against a closed form or a
    /// CPU evaluation of the same formula; diffuse particles against moving cloth, and the removal of gas without
    /// smoke (§7.2.2). Every bound was fixed before the first run.
    /// </summary>
    public class GasTests
    {
        const float R = 0.05f;
        const float D = 2f * R;
        const float G = 9.81f;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        /// <summary>No forces but the one under test.</summary>
        static SolverSettings Settings(int maxParticles, int substeps = 1, int iterations = 1) => new()
        {
            timeStep = 1f / 60f,
            substeps = substeps,
            iterations = iterations,
            maxParticles = maxParticles,
            maxDiffuseParticles = 1024,
            particleRadius = R,
            gravity = Vector3.zero,
            groundPlane = false,
            fluidViscosity = 0f,
            vorticityConfinement = 0f,
            surfaceTension = 0f,
            adhesion = 0f,
            artificialPressure = 0f,
            gasBuoyancy = 0f,
            gasCooling = 0f,
            gasDrag = 0f,
            gasTurbulence = 0f,
            gasCohesion = 0f,
        };

        static FluidSettings Gas(float temperature) =>
            new() { density = 1.2f, group = 4, gas = true, temperature = temperature };

        static Vector3[] Block(Vector3 center, int nx, int ny, int nz) =>
            FluidShapes.Box(center, Quaternion.identity, new Vector3(nx * D, ny * D, nz * D), R);

        /// <summary>A kinematic n × n sheet of particles with spacing 2r in the xz plane around the centre, moving with
        /// the velocity.</summary>
        static int[] Sheet(SolverCore core, int n, Vector3 center, Vector3 velocity)
        {
            int[] slots = SolverTestUtility.Allocate(core, n * n);
            var states = new ParticleState[n * n];
            for (int j = 0; j < n; j++)
            for (int i = 0; i < n; i++)
            {
                var position = center + new Vector3((i - 0.5f * (n - 1)) * D, 0f, (j - 0.5f * (n - 1)) * D);
                states[j * n + i] = new ParticleState(position, 0f, ParticlePhase.Make(1)) { velocity = velocity };
            }
            core.WriteParticles(slots, states);
            return slots;
        }

        /// <summary>Diffuse particles at rest, uniform in the box between the corners.</summary>
        static DiffuseParticle[] Markers(int count, Vector3 min, Vector3 max, int seed)
        {
            var random = new System.Random(seed);
            var markers = new DiffuseParticle[count];
            for (int i = 0; i < count; i++)
            {
                var u = new Vector3((float)random.NextDouble(), (float)random.NextDouble(), (float)random.NextDouble());
                markers[i] = new DiffuseParticle(min + Vector3.Scale(u, max - min), Vector3.zero, 100f);
            }
            return markers;
        }

        /// <summary>
        /// A gas particle at temperature T feels −b·T times gravity: hot gas (T = 1, b = 0.5) rises at 0.5 g, cold gas
        /// floats, a liquid falls at g. Isolated particles, 30 steps of 1/60 s in two substeps; velocities within
        /// 1e-3 of the closed form (relative, at least 1e-3 m/s).
        /// </summary>
        [Test]
        public void Buoyancy_ScalesGravityWithTemperature()
        {
            SolverSettings settings = Settings(64, substeps: 2);
            settings.gravity = new Vector3(0f, -G, 0f);
            settings.gasBuoyancy = 0.5f;
            using var core = new SolverCore(settings);
            using var hot = new FluidInstance(core, Gas(1f));
            using var cold = new FluidInstance(core, Gas(0f));
            using var liquid = new FluidInstance(core, FluidSettings.Default);
            Assert.That(hot.Add(new[] { new Vector3(-2f, 0f, 0f) }, Vector3.zero), Is.True);
            Assert.That(cold.Add(new[] { new Vector3(0f, 0f, 0f) }, Vector3.zero), Is.True);
            Assert.That(liquid.Add(new[] { new Vector3(2f, 0f, 0f) }, Vector3.zero), Is.True);
            Assert.That(core.GasParticleCount, Is.EqualTo(2));
            Assert.That(core.FluidParticleCount, Is.EqualTo(3));

            const int steps = 30;
            for (int i = 0; i < steps; i++)
                core.Step();

            float t = steps * settings.timeStep;
            void Check(FluidInstance fluid, float expected, string name)
            {
                Vector3 v = core.ReadParticle(fluid.Slots[0]).velocity;
                float tolerance = 1e-3f * Mathf.Max(Mathf.Abs(expected), 1f);
                Assert.That(v.y, Is.EqualTo(expected).Within(tolerance), name);
                Assert.That(Mathf.Abs(v.x) + Mathf.Abs(v.z), Is.LessThan(1e-5f), name);
            }
            Check(hot, 0.5f * G * t, "hot gas");
            Check(cold, 0f, "cold gas");
            Check(liquid, -G * t, "liquid");
        }

        /// <summary>
        /// Gas cools as T·e^(−c t): with c = 2/s, T = e^(−1) after 0.5 s, within 1e-5. A liquid keeps T = 0, and
        /// writing a particle resets its temperature to 0.
        /// </summary>
        [Test]
        public void Cooling_IsExponential()
        {
            SolverSettings settings = Settings(64);
            settings.gasCooling = 2f;
            using var core = new SolverCore(settings);
            using var gas = new FluidInstance(core, Gas(1f));
            using var liquid = new FluidInstance(core, FluidSettings.Default);
            Assert.That(gas.Add(new[] { Vector3.zero }, Vector3.zero), Is.True);
            Assert.That(liquid.Add(new[] { new Vector3(2f, 0f, 0f) }, Vector3.zero), Is.True);
            var states = new Vector4[core.ParticleCapacity];
            core.ReadGasStates(states);
            Assert.That(states[gas.Slots[0]].w, Is.EqualTo(1f), "emitted temperature");

            for (int i = 0; i < 30; i++)
                core.Step();
            core.ReadGasStates(states);
            Assert.That(states[gas.Slots[0]].w, Is.EqualTo(Mathf.Exp(-1f)).Within(1e-5f), "cooled gas");
            Assert.That(states[liquid.Slots[0]].w, Is.EqualTo(0f), "liquid");

            int slot = gas.Slots[0];
            core.WriteParticles(new[] { slot }, new[] { core.ReadParticle(slot) });
            core.ReadGasStates(states);
            Assert.That(states[slot], Is.EqualTo(Vector4.zero), "after a write");
        }

        /// <summary>
        /// A heater (rotated box, T = 0.8) heats the gas inside it and nothing else; with cooling c = 1/s the gas
        /// inside stays at 0.8 and cools as 0.8·e^(−c t) once the heater is gone. Within 1e-5.
        /// </summary>
        [Test]
        public void Heater_HeatsOnlyTheGasInsideItsBox()
        {
            SolverSettings settings = Settings(64);
            settings.gasCooling = 1f;
            using var core = new SolverCore(settings);
            using var gas = new FluidInstance(core, Gas(0f));
            // A lies on the long axis of the box rotated by 45° about z; B is inside the unrotated box only; C is
            // beside it in z.
            Vector3[] points = { new(0.3f, 1.3f, 0f), new(0.4f, 1f, 0f), new(0.3f, 1.3f, 0.2f) };
            Assert.That(gas.Add(points, Vector3.zero), Is.True);
            core.SetGasHeaters(new[]
            {
                new SolverGasHeaterShape(new Vector3(0f, 1f, 0f), new Vector3(0.5f, 0.05f, 0.05f),
                    Quaternion.Euler(0f, 0f, 45f), 0.8f),
            });
            Assert.That(core.GasHeaterCount, Is.EqualTo(1));

            var states = new Vector4[core.ParticleCapacity];
            for (int i = 0; i < 10; i++)
                core.Step();
            core.ReadGasStates(states);
            Assert.That(states[gas.Slots[0]].w, Is.EqualTo(0.8f).Within(1e-5f), "inside");
            Assert.That(states[gas.Slots[1]].w, Is.EqualTo(0f), "outside the rotated box");
            Assert.That(states[gas.Slots[2]].w, Is.EqualTo(0f), "beside the box");

            core.SetGasHeaters(ReadOnlySpan<SolverGasHeaterShape>.Empty);
            for (int i = 0; i < 10; i++)
                core.Step();
            core.ReadGasStates(states);
            Assert.That(states[gas.Slots[0]].w, Is.EqualTo(0.8f * Mathf.Exp(-10f / 60f)).Within(1e-5f), "cooling");
        }

        /// <summary>
        /// Drag (Flex Eq. 29) relaxes gas towards the wind at the rate k (1 − ρ/ρ0): one step of a 6 × 6 × 6 block
        /// moving at 1 m/s through still air matches v = e^(−k Δt (1 − ρ_i/ρ0)) for the density of every particle,
        /// recomputed on the CPU, within 2e-3 m/s. The interior, at rest density, keeps its speed; corners lose the
        /// most (below 0.9 m/s). An isolated particle in wind relaxes towards it over 30 steps, within 1e-3.
        /// Redesigned after a first run: with k = 20/s the corners kept 0.905 m/s, so the test did not show the drag
        /// as strongly as it demands (the closed form matched within 1.7e-6 m/s); now k = 50/s, Flex's value.
        /// </summary>
        [Test]
        public void Drag_RelaxesGasBelowRestDensityTowardsTheWind()
        {
            SolverSettings settings = Settings(1024);
            settings.gasDrag = 50f;
            using var core = new SolverCore(settings);
            using var gas = new FluidInstance(core, Gas(0f));
            Vector3[] block = Block(Vector3.zero, 6, 6, 6);
            Assert.That(gas.Add(block, Vector3.right), Is.True);
            float[] densities = FluidTestUtility.Densities(block, null, R);

            core.Step();
            float maxError = 0f, interior = 0f, corner = 1f;
            for (int i = 0; i < block.Length; i++)
            {
                Vector3 v = core.ReadParticle(gas.Slots[i]).velocity;
                float expected = Mathf.Exp(-settings.gasDrag * settings.timeStep * Mathf.Max(0f, 1f - densities[i]));
                maxError = Mathf.Max(maxError, (v - new Vector3(expected, 0f, 0f)).magnitude);
                interior = Mathf.Max(interior, densities[i] >= 1f - 1e-4f ? Mathf.Abs(1f - v.x) : 0f);
                corner = Mathf.Min(corner, v.x);
            }
            Debug.Log($"Drag: max error {maxError:G3} m/s, interior change {interior:G3}, slowest {corner:F4} m/s");
            Assert.That(maxError, Is.LessThan(2e-3f), "velocities against e^(-k dt (1 - rho))");
            Assert.That(interior, Is.LessThan(2e-3f), "interior");
            Assert.That(corner, Is.LessThan(0.9f), "corners slow down");

            gas.Dispose();
            settings.wind = new Vector3(0f, 0f, 1f);
            using var lone = new FluidInstance(core, Gas(0f));
            Assert.That(lone.Add(new[] { new Vector3(5f, 0f, 0f) }, new Vector3(2f, 0f, 0f)), Is.True);
            for (int i = 0; i < 30; i++)
                core.Step();
            double self = FluidKernels.Spiky(0.0, 4.0 * R) / FluidKernels.RestDensity(4.0 * R, D);
            float decay = (float)Math.Exp(-settings.gasDrag * 0.5 * (1.0 - self));
            Vector3 expectedV = settings.wind + (new Vector3(2f, 0f, 0f) - settings.wind) * decay;
            Vector3 lonely = core.ReadParticle(lone.Slots[0]).velocity;
            Assert.That((lonely - expectedV).magnitude, Is.LessThan(1e-3f), $"isolated particle {lonely}");
        }

        /// <summary>
        /// A diffuse particle takes the Poly6-weighted mean velocity of the fluid within h (Flex Eq. 28) and moves by
        /// it. One step of a 10 × 10 × 10 gas block with a smooth velocity field and 300 diffuse particles in and
        /// around it, against the CPU evaluation over the particles as read back after the step (the advection sees
        /// them after the last velocity update): velocity within 1e-5 m/s + 1e-4 relative, position within 1e-6 m
        /// of x + v Δt, age Δt. Particles away from the fluid keep their velocity (no drag, no wind).
        /// </summary>
        [Test]
        public void Diffuse_TakeTheWeightedVelocityOfTheFluid()
        {
            SolverSettings settings = Settings(2048);
            using var core = new SolverCore(settings);
            using var gas = new FluidInstance(core, Gas(0f));
            Vector3[] block = Block(Vector3.zero, 10, 10, 10);
            Assert.That(gas.Add(block, Vector3.zero), Is.True);
            var velocities = new ParticleState[block.Length];
            int[] slots = new int[block.Length];
            for (int i = 0; i < block.Length; i++)
            {
                slots[i] = gas.Slots[i];
                velocities[i] = core.ReadParticle(slots[i]);
                Vector3 x = block[i];
                velocities[i].velocity = new Vector3(0.3f * Mathf.Sin(2f * x.y), 0.2f * Mathf.Cos(3f * x.x), 0.1f);
            }
            core.WriteParticles(slots, velocities);

            var random = new System.Random(5);
            var emitted = new DiffuseParticle[300];
            for (int i = 0; i < emitted.Length; i++)
            {
                var p = new Vector3((float)random.NextDouble() * 1.6f - 0.8f, (float)random.NextDouble() * 1.6f - 0.8f,
                    (float)random.NextDouble() * 1.6f - 0.8f);
                emitted[i] = new DiffuseParticle(p, new Vector3(0.05f, 0f, 0f), 10f);
            }
            core.EmitDiffuseParticles(emitted);
            core.Step();

            var particles = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(particles);
            var diffuse = new DiffuseParticle[core.DiffuseParticleCapacity];
            core.ReadDiffuseParticles(diffuse);
            double h = 4.0 * R;
            int inside = 0;
            float maxVelocityError = 0f, maxPositionError = 0f;
            for (int i = 0; i < emitted.Length; i++)
            {
                Vector3 p0 = emitted[i].position;
                double weight = 0.0;
                var sum = new Vector3();
                foreach (int slot in slots)
                {
                    double w = FluidKernels.Poly6(Vector3.Distance(p0, particles[slot].position), h);
                    weight += w;
                    sum += (float)w * particles[slot].velocity;
                }
                Vector3 expected = weight > 0.0 ? sum / (float)weight : emitted[i].velocity;
                if (weight > 0.0)
                    inside++;
                DiffuseParticle d = diffuse[i];
                float tolerance = 1e-5f + 1e-4f * expected.magnitude;
                maxVelocityError = Mathf.Max(maxVelocityError, (d.velocity - expected).magnitude / tolerance);
                maxPositionError = Mathf.Max(maxPositionError,
                    (d.position - (p0 + d.velocity * settings.timeStep)).magnitude);
                Assert.That(d.age, Is.EqualTo(settings.timeStep).Within(1e-7f), "age");
            }
            Debug.Log($"Diffuse: {inside} of {emitted.Length} inside the fluid, velocity error " +
                $"{maxVelocityError:G3} of the tolerance, position error {maxPositionError:G3} m");
            Assert.That(inside, Is.GreaterThan(100).And.LessThan(emitted.Length), "the sample covers both cases");
            Assert.That(maxVelocityError, Is.LessThanOrEqualTo(1f), "velocity");
            Assert.That(maxPositionError, Is.LessThan(1e-6f), "position");
        }

        /// <summary>
        /// Away from any fluid (here: no particles at all) a diffuse particle relaxes towards the wind at the gas drag
        /// rate, v = w + (v0 − w) e^(−k t), and moves by it, within 1e-4. One that reached its lifetime stops.
        /// </summary>
        [Test]
        public void Diffuse_RelaxTowardsTheWindAwayFromFluid()
        {
            SolverSettings settings = Settings(64);
            settings.gasDrag = 5f;
            settings.wind = new Vector3(0f, 0f, 1f);
            using var core = new SolverCore(settings);
            var v0 = new Vector3(2f, 0f, 0f);
            core.EmitDiffuseParticles(new[]
            {
                new DiffuseParticle(Vector3.zero, v0, 10f),
                new DiffuseParticle(Vector3.one, v0, 0.2f),
            });
            const int steps = 30;
            double dt = settings.timeStep;
            Vector3 x = Vector3.zero, v = v0;
            for (int i = 0; i < steps; i++)
            {
                core.Step();
                v = settings.wind + (v - settings.wind) * (float)Math.Exp(-settings.gasDrag * dt);
                x += v * (float)dt;
            }
            var diffuse = new DiffuseParticle[core.DiffuseParticleCapacity];
            core.ReadDiffuseParticles(diffuse);
            Assert.That((diffuse[0].velocity - v).magnitude, Is.LessThan(1e-4f), $"velocity {diffuse[0].velocity}");
            Assert.That((diffuse[0].position - x).magnitude, Is.LessThan(1e-4f), $"position {diffuse[0].position}");
            Assert.That(diffuse[0].IsAlive, Is.True);

            Assert.That(diffuse[1].IsAlive, Is.False, "past its lifetime");
            Assert.That(diffuse[1].age, Is.LessThan(0.2f + 1.5f * settings.timeStep), "stopped ageing");
            DiffuseParticle frozen = diffuse[1];
            core.Step();
            core.ReadDiffuseParticles(diffuse);
            Assert.That(diffuse[1].position, Is.EqualTo(frozen.position), "a dead particle stays");
            Assert.That(core.DiffuseParticlesEmitted, Is.EqualTo(2));
        }

        /// <summary>
        /// Emitting new diffuse particles keeps the motion of those already out: one particle relaxing towards the wind
        /// while another is emitted before every step matches the closed form of
        /// <see cref="Diffuse_RelaxTowardsTheWindAwayFromFluid"/> within 1e-4, its age is 30 steps within 1e-5.
        /// Regression: uploading new particles straight into the ring lost the steps in between on Metal.
        /// </summary>
        [Test]
        public void Diffuse_KeepTheirMotionWhileOthersAreEmitted()
        {
            SolverSettings settings = Settings(64);
            settings.gasDrag = 5f;
            settings.wind = new Vector3(0f, 0f, 1f);
            using var core = new SolverCore(settings);
            var v0 = new Vector3(2f, 0f, 0f);
            core.EmitDiffuseParticles(new[] { new DiffuseParticle(Vector3.zero, v0, 10f) });
            const int steps = 30;
            double dt = settings.timeStep;
            Vector3 x = Vector3.zero, v = v0;
            for (int i = 0; i < steps; i++)
            {
                if (i > 0)
                    core.EmitDiffuseParticles(new[] { new DiffuseParticle(new Vector3(0f, 1f + i, 0f), v0, 10f) });
                core.Step();
                v = settings.wind + (v - settings.wind) * (float)Math.Exp(-settings.gasDrag * dt);
                x += v * (float)dt;
            }
            var diffuse = new DiffuseParticle[core.DiffuseParticleCapacity];
            core.ReadDiffuseParticles(diffuse);
            Assert.That(diffuse[0].age, Is.EqualTo(steps * settings.timeStep).Within(1e-5f), "age");
            Assert.That((diffuse[0].position - x).magnitude, Is.LessThan(1e-4f), $"position {diffuse[0].position}");
            Assert.That(diffuse[steps - 1].age, Is.EqualTo(settings.timeStep).Within(1e-6f), "the last one");
        }

        /// <summary>
        /// The pool is a ring: new diffuse particles replace the oldest, and of more than fit at once only the newest
        /// survive. Exact.
        /// </summary>
        [Test]
        public void Diffuse_RingReplacesTheOldest()
        {
            SolverSettings settings = Settings(64);
            settings.maxDiffuseParticles = 8;
            using var core = new SolverCore(settings);
            DiffuseParticle[] Batch(int first, int count)
            {
                var batch = new DiffuseParticle[count];
                for (int i = 0; i < count; i++)
                    batch[i] = new DiffuseParticle(new Vector3(first + i, 0f, 0f), Vector3.zero, 100f);
                return batch;
            }
            SortedSet<int> Alive()
            {
                var read = new DiffuseParticle[8];
                core.ReadDiffuseParticles(read);
                var ids = new SortedSet<int>();
                foreach (DiffuseParticle p in read)
                {
                    if (p.IsAlive)
                        ids.Add(Mathf.RoundToInt(p.position.x));
                }
                return ids;
            }

            core.EmitDiffuseParticles(Batch(0, 5));
            core.Step();
            core.EmitDiffuseParticles(Batch(5, 6));
            core.Step();
            Assert.That(Alive(), Is.EquivalentTo(new[] { 3, 4, 5, 6, 7, 8, 9, 10 }), "after 5 + 6");

            core.EmitDiffuseParticles(Batch(100, 20));
            core.Step();
            Assert.That(Alive(), Is.EquivalentTo(new[] { 112, 113, 114, 115, 116, 117, 118, 119 }), "20 at once");
            Assert.That(core.DiffuseParticlesEmitted, Is.EqualTo(31));
        }

        /// <summary>
        /// Diffuse particles stay where a fluid particle could be. Blown down (wind 1 m/s, drag 1000/s) onto a
        /// kinematic sheet of particles with spacing 2r, onto a sphere collider and onto the ground for 1 s:
        /// none ever gets below the sheet's plane, and at the end every one is at least 2r from the sheet's
        /// particles, r from the sphere's surface and r above the ground (1e-4 m tolerance).
        /// </summary>
        [Test]
        public void Diffuse_StayOutOfSolidsShapesAndTheGround()
        {
            SolverSettings settings = Settings(1024);
            settings.groundPlane = true;
            settings.gasDrag = 1000f;
            settings.wind = new Vector3(0f, -1f, 0f);
            using var core = new SolverCore(settings);
            const int n = 20;
            const float sheetY = 0.5f;
            var sheet = new List<Vector3>();
            for (int j = 0; j < n; j++)
            for (int i = 0; i < n; i++)
                sheet.Add(new Vector3((i - 0.5f * (n - 1)) * D, sheetY, (j - 0.5f * (n - 1)) * D));
            int[] slots = SolverTestUtility.Allocate(core, sheet.Count);
            var states = new ParticleState[sheet.Count];
            for (int i = 0; i < sheet.Count; i++)
                states[i] = new ParticleState(sheet[i], 0f, ParticlePhase.Make(1));
            core.WriteParticles(slots, states);

            var sphereCenter = new Vector3(3f, 0.5f, 0f);
            const float sphereRadius = 0.3f;
            core.SetColliders(new[] { SolverColliderShape.Sphere(1, sphereCenter, sphereRadius) });

            var random = new System.Random(3);
            var emitted = new List<DiffuseParticle>();
            for (int i = 0; i < 300; i++)
            {
                float u = (float)random.NextDouble(), w = (float)random.NextDouble();
                var onSheet = new Vector3((u - 0.5f) * 1.6f, sheetY + 0.4f, (w - 0.5f) * 1.6f);
                emitted.Add(new DiffuseParticle(onSheet, Vector3.zero, 100f));
            }
            for (int i = 0; i < 100; i++)
            {
                float u = (float)random.NextDouble(), w = (float)random.NextDouble();
                var onSphere = sphereCenter + new Vector3((u - 0.5f) * 0.4f, 0.5f, (w - 0.5f) * 0.4f);
                emitted.Add(new DiffuseParticle(onSphere, Vector3.zero, 100f));
            }
            for (int i = 0; i < 100; i++)
                emitted.Add(new DiffuseParticle(new Vector3(-3f + 0.01f * i, 0.3f, 0f), Vector3.zero, 100f));
            Assert.That(emitted.Count, Is.LessThanOrEqualTo(settings.maxDiffuseParticles));
            core.EmitDiffuseParticles(emitted.ToArray());

            var diffuse = new DiffuseParticle[core.DiffuseParticleCapacity];
            float lowest = float.PositiveInfinity;
            for (int step = 0; step < 60; step++)
            {
                core.Step();
                core.ReadDiffuseParticles(diffuse);
                for (int i = 0; i < 300; i++)
                    lowest = Mathf.Min(lowest, diffuse[i].position.y);
            }

            float closestToSheet = float.PositiveInfinity, closestToSphere = float.PositiveInfinity;
            float lowestOnGround = float.PositiveInfinity;
            for (int i = 0; i < 300; i++)
            {
                foreach (Vector3 s in sheet)
                    closestToSheet = Mathf.Min(closestToSheet, Vector3.Distance(diffuse[i].position, s));
            }
            for (int i = 300; i < 400; i++)
                closestToSphere = Mathf.Min(closestToSphere, Vector3.Distance(diffuse[i].position, sphereCenter));
            for (int i = 400; i < 500; i++)
                lowestOnGround = Mathf.Min(lowestOnGround, diffuse[i].position.y);
            Debug.Log($"Diffuse: lowest over the sheet {lowest:F4}, closest to a sheet particle {closestToSheet:F4}, " +
                $"to the sphere centre {closestToSphere:F4}, lowest on the ground {lowestOnGround:F4}");
            Assert.That(lowest, Is.GreaterThan(sheetY), "below the sheet");
            Assert.That(closestToSheet, Is.GreaterThanOrEqualTo(2f * R - 1e-4f), "sheet particles");
            Assert.That(closestToSphere, Is.GreaterThanOrEqualTo(sphereRadius + R - 1e-4f), "sphere");
            Assert.That(lowestOnGround, Is.GreaterThanOrEqualTo(R - 1e-4f), "ground");
        }

        /// <summary>
        /// Diffuse particles are not pushed through a cloth that moves into them, even when it moves farther in a step
        /// than the distance they keep from its particles. A kinematic 12 × 12 sheet with spacing 2r sweeps at 1, 2, 3
        /// and 4 r per step (3 to 12 m/s) for 12 steps through 600 diffuse particles at rest 2.5r to 5r in front of
        /// it: after every step none within 9r of the sheet's middle (measured in its plane) is behind it, and every
        /// one there is at least r from every sheet particle; at the end at least 90 % of them are still there,
        /// carried in front of the sheet.
        /// </summary>
        [Test]
        public void Diffuse_DoNotCrossAFastSheet()
        {
            int[] speeds = { 1, 2, 3, 4 };
            var behind = new int[speeds.Length];
            var inside = new int[speeds.Length];
            var closest = new float[speeds.Length];
            DiffuseParticle[] markers = Markers(600, new Vector3(-6f * R, -5f * R, -6f * R),
                new Vector3(6f * R, -2.5f * R, 6f * R), 7);
            for (int s = 0; s < speeds.Length; s++)
            {
                SolverSettings settings = Settings(1024);
                using var core = new SolverCore(settings);
                float speed = speeds[s] * R / settings.timeStep;
                int[] sheet = Sheet(core, 12, Vector3.zero, new Vector3(0f, -speed, 0f));
                core.EmitDiffuseParticles(markers);

                var diffuse = new DiffuseParticle[core.DiffuseParticleCapacity];
                var particles = new ParticleState[core.ParticleCapacity];
                closest[s] = float.PositiveInfinity;
                for (int step = 0; step < 12; step++)
                {
                    core.Step();
                    core.ReadDiffuseParticles(diffuse);
                    core.ReadParticles(particles);
                    float sheetY = particles[sheet[0]].position.y;
                    inside[s] = 0;
                    for (int i = 0; i < markers.Length; i++)
                    {
                        Vector3 p = diffuse[i].position;
                        if (Mathf.Abs(p.x) >= 9f * R || Mathf.Abs(p.z) >= 9f * R)
                            continue;
                        inside[s]++;
                        if (p.y > sheetY)
                            behind[s]++;
                        foreach (int slot in sheet)
                            closest[s] = Mathf.Min(closest[s], Vector3.Distance(p, particles[slot].position));
                    }
                }
                Debug.Log($"Fast sheet, {speeds[s]} r per step: {behind[s]} behind it, closest {closest[s] / R:F3} r, " +
                    $"{inside[s]} of {markers.Length} in front of its middle at the end");
            }
            for (int s = 0; s < speeds.Length; s++)
            {
                string name = $"{speeds[s]} r per step";
                Assert.That(behind[s], Is.Zero, name);
                Assert.That(closest[s], Is.GreaterThanOrEqualTo(R), name);
                Assert.That(inside[s], Is.GreaterThanOrEqualTo(0.9f * markers.Length), name);
            }
        }

        /// <summary>
        /// Diffuse particles between two layers of a cloth that close up to less than 4r apart, where no place is 2r
        /// from both, stay between them and are not pushed through either. Two kinematic 20 × 20 sheets with spacing
        /// 2r, the upper one shifted by r along x and z, close from 8.5r to 2.5r apart at r per step each and then rest
        /// for three steps, with 600 diffuse particles at rest within 2r of the middle plane between them: after every
        /// step none within 15r of the middle (measured in the sheets' plane) is outside the layers, and at the end at
        /// least 90 % of them are there.
        /// </summary>
        [Test]
        public void Diffuse_StayBetweenTwoClosingSheets()
        {
            SolverSettings settings = Settings(1024);
            using var core = new SolverCore(settings);
            float speed = R / settings.timeStep;
            int[] lower = Sheet(core, 20, new Vector3(0f, -4.25f * R, 0f), new Vector3(0f, speed, 0f));
            int[] upper = Sheet(core, 20, new Vector3(R, 4.25f * R, R), new Vector3(0f, -speed, 0f));
            DiffuseParticle[] markers = Markers(600, new Vector3(-6f * R, -2f * R, -6f * R),
                new Vector3(6f * R, 2f * R, 6f * R), 11);
            core.EmitDiffuseParticles(markers);

            var diffuse = new DiffuseParticle[core.DiffuseParticleCapacity];
            var particles = new ParticleState[core.ParticleCapacity];
            void Stop(int[] slots)
            {
                var states = new ParticleState[slots.Length];
                for (int i = 0; i < slots.Length; i++)
                    states[i] = new ParticleState(particles[slots[i]].position, 0f, ParticlePhase.Make(1));
                core.WriteParticles(slots, states);
            }

            int outside = 0, inside = 0;
            float gap = 0f;
            for (int step = 0; step < 6; step++)
            {
                if (step == 3)
                {
                    Stop(lower);
                    Stop(upper);
                }
                core.Step();
                core.ReadDiffuseParticles(diffuse);
                core.ReadParticles(particles);
                float lowerY = particles[lower[0]].position.y, upperY = particles[upper[0]].position.y;
                gap = upperY - lowerY;
                inside = 0;
                for (int i = 0; i < markers.Length; i++)
                {
                    Vector3 p = diffuse[i].position;
                    if (Mathf.Abs(p.x) >= 15f * R || Mathf.Abs(p.z) >= 15f * R)
                        continue;
                    inside++;
                    if (p.y < lowerY || p.y > upperY)
                        outside++;
                }
            }
            Debug.Log($"Closing sheets: gap {gap / R:F3} r, {outside} outside the layers, {inside} of " +
                $"{markers.Length} between their middles at the end");
            Assert.That(gap, Is.EqualTo(2.5f * R).Within(1e-4f), "the sheets close to 2.5r");
            Assert.That(outside, Is.Zero, "pushed through a sheet");
            Assert.That(inside, Is.GreaterThanOrEqualTo(0.9f * markers.Length), "between the sheets");
        }

        /// <summary>
        /// Gas that needs smoke (FluidSettings.removeWithoutSmoke, Flex §7.2.2) leaves the simulation in the first
        /// frame in which no diffuse particle came within h = 4r of it, and only then. A gas block of 10 × 6 × 6
        /// particles at rest around a dense plane of smoke at x = 0 (spacing r/2, alive for three steps): after the
        /// first step the 144 within h of the plane (|x| ≤ 3r) are still there and the 216 beyond it (|x| ≥ 5r) were
        /// drained and freed; the next two steps change nothing; in the fourth, with the smoke gone, the rest go. Gas
        /// without the setting and a liquid with it, both far from the smoke, keep all their particles. Exact counts.
        /// </summary>
        [Test]
        public void SmokelessGas_IsRemoved()
        {
            SolverSettings settings = Settings(1024);
            using var core = new SolverCore(settings);
            FluidSettings plumeSettings = Gas(0f);
            plumeSettings.removeWithoutSmoke = true;
            FluidSettings waterSettings = FluidSettings.Default;
            waterSettings.removeWithoutSmoke = true;
            using var plume = new FluidInstance(core, plumeSettings);
            using var room = new FluidInstance(core, Gas(0f));
            using var water = new FluidInstance(core, waterSettings);
            Vector3[] block = Block(Vector3.zero, 10, 6, 6);
            Assert.That(plume.Add(block, Vector3.zero), Is.True);
            Assert.That(room.Add(Block(new Vector3(3f, 0f, 0f), 4, 4, 4), Vector3.zero), Is.True);
            Assert.That(water.Add(Block(new Vector3(-3f, 0f, 0f), 4, 4, 4), Vector3.zero), Is.True);
            Assert.That(core.GasParticleCount, Is.EqualTo(block.Length + 64));

            var smoke = new List<DiffuseParticle>();
            for (int j = 0; j < 29; j++)
            for (int k = 0; k < 29; k++)
            {
                var position = new Vector3(0f, (j - 14) * 0.5f * R, (k - 14) * 0.5f * R);
                smoke.Add(new DiffuseParticle(position, Vector3.zero, 2.5f * settings.timeStep));
            }
            core.EmitDiffuseParticles(smoke.ToArray());
            int near = 0;
            foreach (Vector3 p in block)
                near += Mathf.Abs(p.x) < 4f * R ? 1 : 0;
            Assert.That(near, Is.EqualTo(144), "the block");

            var particles = new ParticleState[core.ParticleCapacity];
            void Frame(int expected, string name)
            {
                core.Step();
                core.ProcessDrainedParticles();
                Assert.That(plume.Count, Is.EqualTo(expected), name);
                Assert.That(plume.DrainedCount, Is.EqualTo(block.Length - expected), name);
                Assert.That(room.Count, Is.EqualTo(64), name);
                Assert.That(water.Count, Is.EqualTo(64), name);
                Assert.That(core.GasParticleCount, Is.EqualTo(expected + 64), name);
                core.ReadParticles(particles);
                foreach (int slot in plume.Slots)
                    Assert.That(Mathf.Abs(particles[slot].position.x), Is.LessThan(4f * R), name);
            }
            Frame(near, "first step");
            Frame(near, "second step");
            Frame(near, "third step");
            Frame(0, "smoke gone");
        }

        /// <summary>
        /// The vortex strength of gas follows Flex Eq. 31 with the baroclinic term β (∇s + s n) × g, s = −b T. One
        /// step of an 8 × 8 × 8 block at rest whose −x half is hot (T = 1, b = 0.5, β = 2) against the CPU evaluation
        /// at the positions and densities read back after the step: within 1e-3 of the largest |ω| (the stretching
        /// term vanishes at rest). Signs as in nature: where hot gas rises past cold gas (x = 0) the vortices turn
        /// −z, at the hot block's free face at −x they turn +z.
        /// </summary>
        [Test]
        public void Baroclinity_MatchesEquation31()
        {
            SolverSettings settings = Settings(1024);
            settings.gravity = new Vector3(0f, -G, 0f);
            settings.gasBuoyancy = 0.5f;
            settings.gasTurbulence = 2f;
            using var core = new SolverCore(settings);
            using var hot = new FluidInstance(core, Gas(1f));
            using var cold = new FluidInstance(core, Gas(0f));
            Vector3[] block = Block(Vector3.zero, 8, 8, 8);
            var hotPoints = new List<Vector3>();
            var coldPoints = new List<Vector3>();
            foreach (Vector3 p in block)
                (p.x < 0f ? hotPoints : coldPoints).Add(p);
            Assert.That(hot.Add(hotPoints.ToArray(), Vector3.zero), Is.True);
            Assert.That(cold.Add(coldPoints.ToArray(), Vector3.zero), Is.True);

            core.Step();
            var particles = new ParticleState[core.ParticleCapacity];
            var states = new Vector4[core.ParticleCapacity];
            var densities = new float[core.ParticleCapacity];
            core.ReadParticles(particles);
            core.ReadGasStates(states);
            core.ReadFluidDensities(densities);

            var slots = new List<int>(hot.Slots);
            slots.AddRange(cold.Slots);
            double h = 4.0 * R, inverseRestDensity = 1.0 / FluidKernels.RestDensity(h, D);
            float volume0 = D * D * D;
            var expected = new Dictionary<int, Vector3>();
            float largest = 0f;
            foreach (int i in slots)
            {
                Vector3 xi = particles[i].position;
                float si = -settings.gasBuoyancy * states[i].w;
                Vector3 scaleGradient = Vector3.zero, densityGradient = Vector3.zero;
                foreach (int j in slots)
                {
                    Vector3 d = xi - particles[j].position;
                    float r = d.magnitude;
                    if (j == i || r >= h)
                        continue;
                    Vector3 gradient = -(float)FluidKernels.SpikyGradient(r, h) / r * d;
                    densityGradient += gradient;
                    float sj = -settings.gasBuoyancy * states[j].w;
                    scaleGradient += volume0 / densities[j] * (sj - si) * gradient;
                }
                Vector3 n = densityGradient * (float)inverseRestDensity;
                Vector3 omega = settings.timeStep * settings.gasTurbulence *
                    Vector3.Cross(scaleGradient + si * n, settings.gravity);
                expected[i] = omega;
                largest = Mathf.Max(largest, omega.magnitude);
            }

            float maxError = 0f, interface_ = 0f, face = 0f;
            int interfaceCount = 0, faceCount = 0;
            foreach (int i in slots)
            {
                Vector3 omega = states[i];
                maxError = Mathf.Max(maxError, (omega - expected[i]).magnitude);
                Vector3 x = particles[i].position;
                bool interior = Mathf.Abs(x.y) < 2f * D && Mathf.Abs(x.z) < 2f * D;
                if (interior && Mathf.Abs(x.x) < D)
                {
                    interface_ += omega.z;
                    interfaceCount++;
                }
                if (interior && x.x < -3f * D)
                {
                    face += omega.z;
                    faceCount++;
                }
            }
            interface_ /= interfaceCount;
            face /= faceCount;
            Debug.Log($"Baroclinity: largest |omega| {largest:G4} 1/s^2, max error {maxError:G3}, mean omega_z at the " +
                $"interface {interface_:G4}, at the free face {face:G4}");
            Assert.That(largest, Is.GreaterThan(0.1f), "the test produces vortices");
            Assert.That(maxError, Is.LessThan(1e-3f * largest), "against Eq. 31");
            Assert.That(interface_, Is.LessThan(0f), "hot rising past cold");
            Assert.That(face, Is.GreaterThan(0f), "hot gas at a free surface");
        }

        /// <summary>
        /// The vortex strengths drive the gas around them (Flex Eq. 32): f_i = Σ_j V_j W(x_ij) (ω_j × x_ij), Poly6.
        /// One step of an 8 × 8 × 8 block at rest with ω = 200 ẑ /s² in a ball around its centre, against the CPU
        /// evaluation: velocities within 1e-3 of the largest. Particles 1-3 spacings on +x of the centre move +y (the
        /// sense of ω). Redesigned after a first run: with ω = 2/s² the velocities (7.6e-4 m/s) were below the 1e-3 m/s
        /// the test demands, and their error was that of rounding the positions (one ulp of 0.35 m per Δt, 1.8e-6 m/s).
        /// </summary>
        [Test]
        public void VortexForce_MatchesEquation32()
        {
            SolverSettings settings = Settings(1024);
            settings.gasTurbulence = 1f;
            using var core = new SolverCore(settings);
            using var gas = new FluidInstance(core, Gas(0f));
            Vector3[] block = Block(Vector3.zero, 8, 8, 8);
            Assert.That(gas.Add(block, Vector3.zero), Is.True);
            var states = new Vector4[core.ParticleCapacity];
            core.ReadGasStates(states);
            var particles = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(particles);
            foreach (int slot in gas.Slots)
            {
                if (particles[slot].position.magnitude < 2.5f * D)
                    states[slot] = new Vector4(0f, 0f, 200f, 0f);
            }
            core.WriteGasStates(states);

            core.Step();
            var densities = new float[core.ParticleCapacity];
            var after = new Vector4[core.ParticleCapacity];
            core.ReadParticles(particles);
            core.ReadFluidDensities(densities);
            core.ReadGasStates(after);
            double h = 4.0 * R;
            float volume0 = D * D * D;
            float largest = 0f, maxError = 0f, right = 0f;
            int rightCount = 0;
            var expected = new Dictionary<int, Vector3>();
            foreach (int i in gas.Slots)
            {
                Vector3 xi = particles[i].position;
                var a = Vector3.zero;
                foreach (int j in gas.Slots)
                {
                    Vector3 d = xi - particles[j].position;
                    float r = d.magnitude;
                    if (j == i || r >= h)
                        continue;
                    a += volume0 / densities[j] * (float)FluidKernels.Poly6(r, h) * Vector3.Cross(after[j], d);
                }
                expected[i] = settings.timeStep * a;
                largest = Mathf.Max(largest, expected[i].magnitude);
            }
            foreach (int i in gas.Slots)
            {
                Vector3 v = particles[i].velocity;
                maxError = Mathf.Max(maxError, (v - expected[i]).magnitude);
                Vector3 x = particles[i].position;
                if (x.x > D && x.x < 3f * D && Mathf.Abs(x.y) < D && Mathf.Abs(x.z) < D)
                {
                    right += v.y;
                    rightCount++;
                }
            }
            right /= rightCount;
            Debug.Log($"Vortex force: largest |v| {largest:G4} m/s, max error {maxError:G3}, mean v_y right of the " +
                $"centre {right:G4}");
            Assert.That(largest, Is.GreaterThan(1e-3f), "the test moves the gas");
            Assert.That(maxError, Is.LessThan(1e-3f * largest), "against Eq. 32");
            Assert.That(right, Is.GreaterThan(0f), "turns with omega");
        }
    }
}
