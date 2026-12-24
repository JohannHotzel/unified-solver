using System;
using System.Linq;
using NUnit.Framework;
using UnityEngine;
using Random = System.Random;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Fast particles leave a shape, or a sheet of particles, on the side they came from. A contact that only looks at
    /// where a particle is pushes it to the nearest side, which is the wrong one once it is deep enough inside. All
    /// scenes run at the project's time step of 0.02 s with 3 substeps of 4 iterations, and the particles are so fast
    /// that they go deeper than half of the obstacle, or through it, within one substep. The bounds were set before the
    /// first run: not one particle on the other side after any step.
    /// </summary>
    public class ContactDirectionTests
    {
        const float R = 0.01f;
        const int Count = 200;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        static SolverSettings Settings(float particleRadius = R)
        {
            SolverSettings settings = SolverTestUtility.Settings(substeps: 3, iterations: 4);
            settings.timeStep = 0.02f;
            settings.particleRadius = particleRadius;
            settings.maxParticles = 4096;
            return settings;
        }

        public enum Wall
        {
            EndsAtTheGround,
            Thin,
            ThinAndTurned,
            Moving,
            ThinCapsule,
            SmallSphere,
            ThinField,
        }

        /// <summary>
        /// Particles fly at a wall at 5 m/s, 3.3 cm per substep:
        ///  - at one 10 cm thick that ends at the ground, from up to 4 cm above the ground;
        ///  - at one 1 cm thick, straight and turned, and at one 2 cm thick as a baked distance field;
        ///  - at the middle of a capsule 2 cm and a sphere 4 cm thick, where nothing deflects them sideways;
        ///  - or they rest and the wall, 1 cm thick, moves at them.
        /// No particle may be behind the middle of the wall after any step, and none below the ground. (A particle in
        /// front is at least r in front of the wall, so the middle leaves room for rounding only.)
        /// </summary>
        [Test]
        public void Shapes_KeepFastParticlesOnTheirSide([Values] Wall wall)
        {
            const float speed = 5f;
            SolverSettings settings = Settings();
            settings.groundPlane = wall == Wall.EndsAtTheGround;
            settings.staticFriction = settings.dynamicFriction = 0f;  // like water, or friction stops them in the wall
            using var core = new SolverCore(settings);
            bool moving = wall == Wall.Moving;
            Quaternion turn = wall == Wall.ThinAndTurned ? Quaternion.Euler(20f, 35f, 10f) : Quaternion.identity;
            var thin = new Vector3(0.005f, 1f, 1f);
            SolverSdf field = null;
            try
            {
                SolverColliderShape shape;
                switch (wall)
                {
                    case Wall.EndsAtTheGround:
                        shape = SolverColliderShape.Box(1, new Vector3(0f, 0.5f, 0f), turn, new Vector3(0.05f, 0.5f, 1f));
                        break;
                    case Wall.ThinCapsule:
                        shape = SolverColliderShape.Capsule(1, Vector3.zero, turn, 0.01f, 1f);
                        break;
                    case Wall.SmallSphere:
                        shape = SolverColliderShape.Sphere(1, Vector3.zero, 0.02f);
                        break;
                    case Wall.ThinField:
                        // Fields need cells smaller than the wall; the cube is squashed before the bake.
                        Mesh slab = Slab(new Vector3(0.02f, 0.3f, 0.3f));
                        field = SdfBaker.Bake(slab, cellsAlongLongestAxis: 60, paddingCells: 4);
                        UnityEngine.Object.DestroyImmediate(slab);
                        shape = SolverColliderShape.FromSdf(1, field, Vector3.zero, turn, 1f);
                        break;
                    default:
                        shape = SolverColliderShape.Box(1, Vector3.zero, turn, thin);
                        break;
                }
                shape.staticFriction = shape.dynamicFriction = 0f;
                core.SetColliders(new[] { shape });

                // Their distances to the wall are spread over more than one substep's way, so they reach every depth.
                float halfThickness = wall switch
                {
                    Wall.EndsAtTheGround => 0.05f,
                    Wall.ThinCapsule or Wall.ThinField => 0.01f,
                    Wall.SmallSphere => 0.02f,
                    _ => 0.005f,
                };
                float spreadY = wall == Wall.SmallSphere ? 0f : 0.1f;
                float spreadZ = wall is Wall.SmallSphere or Wall.ThinCapsule ? 0f : 0.1f;
                var random = new Random(3);
                var states = new ParticleState[Count];
                for (int i = 0; i < Count; i++)
                {
                    var p = new Vector3(-halfThickness - 1.05f * R - 0.1f * Next(random),
                        spreadY * (2f * Next(random) - 1f), spreadZ * (2f * Next(random) - 1f));
                    if (wall == Wall.EndsAtTheGround)
                        p.y = R + 0.03f * Next(random);
                    states[i] = new ParticleState(turn * p, 1f)
                    {
                        velocity = moving ? Vector3.zero : turn * new Vector3(speed, 0f, 0f),
                    };
                }
                int[] slots = SolverTestUtility.Allocate(core, Count);
                core.WriteParticles(slots, states);

                // A shape is at rest in the first step that sees it.
                if (moving)
                    core.Step();
                var all = new ParticleState[core.ParticleCapacity];
                int behind = 0;
                float lowest = float.PositiveInfinity;
                for (int step = 1; step <= 10; step++)
                {
                    if (moving)
                    {
                        shape.position = new Vector3(-speed * settings.timeStep * step, 0f, 0f);
                        core.SetColliders(new[] { shape });
                    }
                    core.Step();
                    core.ReadParticles(all);
                    behind = Math.Max(behind, slots.Count(s =>
                        (Quaternion.Inverse(turn) * (all[s].position - shape.position)).x > 0f));
                    lowest = Mathf.Min(lowest, slots.Min(s => all[s].position.y));
                }
                TestContext.WriteLine($"{wall}: at most {behind} of {Count} behind the wall, lowest {lowest:F4} m");
                Assert.That(behind, Is.Zero, "particles behind the wall");
                if (settings.groundPlane)
                    Assert.That(lowest, Is.GreaterThanOrEqualTo(0f), "below the ground");
            }
            finally
            {
                if (field != null)
                    UnityEngine.Object.DestroyImmediate(field);
            }
        }

        /// <summary>
        /// Gas flies at a sheet of pinned particles on a lattice of spacing 2r, the densest cloth, with 2 and 5 m/s at
        /// r = 2 cm: up to 1.7 r per substep and 5 r per step, a little faster than in the scene of smoke and cloth. The particles start
        /// at random places above it, too far apart to push each other. None may be below
        /// the sheet after any step, and in the end all of them are at least 1.4 r above it: on the gap in the middle
        /// of four particles a sphere sinks down to √2 r.
        /// </summary>
        [Test]
        public void Sheets_KeepFastGasOnItsSide([Values(2f, 5f)] float speed)
        {
            const float r = 0.02f;
            const int side = 20;
            SolverSettings settings = Settings(r);
            settings.gasDrag = 0f;  // it would slow the gas down before it arrives
            using var core = new SolverCore(settings);
            int[] sheet = SolverTestUtility.Allocate(core, side * side);
            core.WriteParticles(sheet, Enumerable.Range(0, side * side).Select(i => new ParticleState(
                new Vector3((i % side - 0.5f * (side - 1)) * 2f * r, 0f, (i / side - 0.5f * (side - 1)) * 2f * r), 0f))
                .ToArray());
            var random = new Random(4);
            FluidSettings gas = FluidSettings.Smoke;
            gas.temperature = 0f;
            // One particle per 8r × 8r, beyond the kernel of its neighbours.
            var positions = new Vector3[16];
            var all = new ParticleState[core.ParticleCapacity];
            int below = 0, tried = 0;
            float closest = float.PositiveInfinity;
            for (int run = 0; run < 12; run++)
            {
                for (int i = 0; i < positions.Length; i++)
                {
                    positions[i] = new Vector3((i % 4 - 1.5f) * 8f * r + 2f * r * Next(random),
                        (2.05f + 4f * Next(random)) * r, (i / 4 - 1.5f) * 8f * r + 2f * r * Next(random));
                }
                using var fluid = new FluidInstance(core, gas);
                Assert.That(fluid.Add(positions, new Vector3(0f, -speed, 0f)), Is.True);
                for (int step = 0; step < 6; step++)
                {
                    core.Step();
                    core.ReadParticles(all);
                    below = Math.Max(below, fluid.Slots.Count(s => all[s].position.y <= 0f));
                }
                tried += positions.Length;
                closest = Mathf.Min(closest, fluid.Slots.Min(s => all[s].position.y));
            }
            TestContext.WriteLine($"{speed} m/s: at most {below} of {positions.Length} at once below the sheet, " +
                $"{tried} tried, lowest at the end {closest / r:F3} r");
            Assert.That(below, Is.Zero, "gas below the sheet");
            Assert.That(closest, Is.GreaterThanOrEqualTo(1.4f * r), "gas in the sheet");
        }

        /// <summary>
        /// Smoke, which the gas would carry, flies on its own at 5 m/s (10 cm per step) at a wall 1 cm thick. None may
        /// be behind it after any step.
        /// </summary>
        [Test]
        public void Shapes_KeepFastSmokeOnItsSide()
        {
            SolverSettings settings = Settings();
            settings.maxDiffuseParticles = Count;
            settings.wind = new Vector3(5f, 0f, 0f);
            using var core = new SolverCore(settings);
            core.SetColliders(new[]
            {
                SolverColliderShape.Box(1, Vector3.zero, Quaternion.identity, new Vector3(0.005f, 1f, 1f)),
            });
            var random = new Random(5);
            var smoke = new DiffuseParticle[Count];
            for (int i = 0; i < Count; i++)
            {
                smoke[i] = new DiffuseParticle(new Vector3(-0.03f - 0.1f * Next(random), Next(random) - 0.5f,
                    Next(random) - 0.5f), settings.wind, lifetime: 100f);
            }
            core.EmitDiffuseParticles(smoke);
            var all = new DiffuseParticle[core.DiffuseParticleCapacity];
            int behind = 0;
            for (int step = 0; step < 10; step++)
            {
                core.Step();
                core.ReadDiffuseParticles(all);
                behind = Math.Max(behind, all.Count(p => p.IsAlive && p.position.x > 0f));
            }
            TestContext.WriteLine($"at most {behind} of {Count} behind the wall");
            Assert.That(behind, Is.Zero, "smoke behind the wall");
        }

        static float Next(Random random) => (float)random.NextDouble();

        static Mesh Slab(Vector3 size)
        {
            Mesh slab = UnityEngine.Object.Instantiate(Resources.GetBuiltinResource<Mesh>("Cube.fbx"));
            slab.vertices = slab.vertices.Select(v => Vector3.Scale(v, size)).ToArray();
            slab.RecalculateBounds();
            return slab;
        }
    }
}
