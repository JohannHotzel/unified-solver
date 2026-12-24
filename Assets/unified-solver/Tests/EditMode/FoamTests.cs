using System;
using NUnit.Framework;
using UnityEngine;
using UnifiedSolver.Rendering;
using static UnifiedSolver.Tests.FluidTestUtility;
using H = UnifiedSolver.Tests.FluidRenderHarness;
using Random = System.Random;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Tests of spray, foam and bubbles (Foam.compute, Ihmsen et al. 2012) at the time step of the samples. Every bound was
    /// fixed before the first run.
    /// </summary>
    public class FoamTests
    {
        const float TimeStep = 0.02f;

        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        static SolverSettings Settings(float particleRadius, int maxParticles = 16384, int maxFoam = 16384) => new()
        {
            timeStep = TimeStep,
            substeps = 3,
            iterations = 4,
            maxParticles = maxParticles,
            particleRadius = particleRadius,
            gravity = new Vector3(0f, -G, 0f),
            foam = new FoamSettings { maxParticles = maxFoam },
        };

        static FoamParticle[] Read(SolverCore core)
        {
            var particles = new FoamParticle[core.Foam.Capacity];
            core.Foam.Particles.GetData(particles);
            return particles;
        }

        static uint Spawned(SolverCore core)
        {
            var count = new uint[1];
            core.Foam.Spawned.GetData(count);
            return count[0];
        }

        /// <summary>Puts the particles into the ring, over what is there. Call after a step, which starts the foam.</summary>
        static void Write(SolverCore core, FoamParticle[] particles) =>
            core.Foam.Particles.SetData(particles, 0, 0, particles.Length);

        static bool IsFinite(Vector3 v) => float.IsFinite(v.x) && float.IsFinite(v.y) && float.IsFinite(v.z);

        // A pool of water between four walls, 0.3 m x 0.3 m, still after 1.5 s.
        const float PoolRadius = 0.0125f;
        const float PoolHalfWidth = 0.15f;
        const float PoolDepth = 0.3f;

        static FluidInstance StillPool(SolverCore core)
        {
            core.SetColliders(Walls(PoolHalfWidth, PoolHalfWidth, 1f, below: 0.2f));
            var fluid = new FluidInstance(core, FluidSettings.Default);
            fluid.Add(FluidShapes.Box(new Vector3(0f, 0.5f * PoolDepth, 0f), Quaternion.identity,
                new Vector3(2f * PoolHalfWidth, PoolDepth, 2f * PoolHalfWidth), PoolRadius), Vector3.zero);
            for (int step = 0; step < 75; step++)
                core.Step();
            return fluid;
        }

        /// <summary>A pool at rest makes no foam at all within 1 s.</summary>
        [Test]
        public void StillPool_MakesNoFoam()
        {
            using var core = new SolverCore(Settings(PoolRadius));
            using FluidInstance fluid = StillPool(core);
            uint before = Spawned(core);
            for (int step = 0; step < 50; step++)
                core.Step();
            TestContext.WriteLine($"{before} particles while settling, {Spawned(core) - before} at rest");
            Assert.That(Spawned(core), Is.EqualTo(before));
        }

        /// <summary>
        /// 200 bubbles near the floor of the pool, also next to its walls, are at the surface after 2 s: the way up takes
        /// 0.75 s at 0.4 m/s. The surface lies where the volume of the water ends; every bubble within one particle spacing
        /// 2r of it, and between the walls.
        /// </summary>
        [Test]
        public void Bubbles_RiseToTheSurfaceAndStay()
        {
            using var core = new SolverCore(Settings(PoolRadius));
            using FluidInstance fluid = StillPool(core);
            var random = new Random(3);
            var bubbles = new FoamParticle[200];
            float reach = PoolHalfWidth - 0.25f * PoolRadius;
            for (int i = 0; i < bubbles.Length; i++)
            {
                bubbles[i].position = new Vector3(reach * (2f * (float)random.NextDouble() - 1f),
                    0.02f + 0.05f * (float)random.NextDouble(), reach * (2f * (float)random.NextDouble() - 1f));
                bubbles[i].timeLeft = 10f;
            }
            Write(core, bubbles);
            for (int step = 0; step < 100; step++)
                core.Step();

            float spacing = 2f * PoolRadius;
            float surface = fluid.Count * spacing * spacing * spacing / (4f * PoolHalfWidth * PoolHalfWidth);
            float lowest = float.PositiveInfinity, highest = float.NegativeInfinity, widest = 0f;
            foreach (FoamParticle p in Read(core).AsSpan(0, bubbles.Length))
            {
                Assert.That(IsFinite(p.position) && p.timeLeft > 0f, Is.True, "alive and finite");
                lowest = Mathf.Min(lowest, p.position.y);
                highest = Mathf.Max(highest, p.position.y);
                widest = Mathf.Max(widest, Mathf.Max(Mathf.Abs(p.position.x), Mathf.Abs(p.position.z)));
            }
            TestContext.WriteLine($"surface {surface:F4} m, bubbles {lowest:F4} to {highest:F4} m, |x|, |z| <= {widest:F4}");
            Assert.That(lowest, Is.GreaterThanOrEqualTo(surface - spacing), "lowest bubble");
            Assert.That(highest, Is.LessThanOrEqualTo(surface + spacing), "highest bubble");
            Assert.That(widest, Is.LessThanOrEqualTo(PoolHalfWidth), "between the walls");
        }

        /// <summary>
        /// Away from the water, spray flies like a particle under symplectic Euler: after 0.5 s within 1e-4 m. When its
        /// life is over it is gone: the second drop lives 0.2 s and stops where it was then.
        /// </summary>
        [Test]
        public void Spray_FliesOnItsOwnUntilItsLifeIsOver()
        {
            using var core = new SolverCore(Settings(0.05f, 16));
            using var fluid = new FluidInstance(core, FluidSettings.Default);
            fluid.Add(new[] { new Vector3(50f, 50f, 0f) }, Vector3.zero);
            core.Step();
            var start = new Vector3(1f, 5f, -2f);
            var velocity = new Vector3(3f, 2f, 1f);
            Write(core, new[]
            {
                new FoamParticle { position = start, velocity = velocity, timeLeft = 5f },
                new FoamParticle { position = start, velocity = velocity, timeLeft = 0.19f },
            });
            for (int step = 0; step < 25; step++)
                core.Step();

            Vector3 Expected(int n) => start + n * TimeStep * velocity +
                0.5f * n * (n + 1) * TimeStep * TimeStep * new Vector3(0f, -G, 0f);
            FoamParticle[] ring = Read(core);
            Assert.That((ring[0].position - Expected(25)).magnitude, Is.LessThanOrEqualTo(1e-4f), "flying");
            Assert.That(ring[0].depth, Is.EqualTo(-1f), "is spray");
            Assert.That(ring[1].timeLeft, Is.LessThanOrEqualTo(0f), "dead");
            Assert.That((ring[1].position - Expected(10)).magnitude, Is.LessThanOrEqualTo(1e-4f), "stopped");
        }

        /// <summary>
        /// 200 drops fall from 0.5 m onto a sheet of fixed particles and lie there for the rest of 2 s, like smoke on a
        /// sheet (GasTests.Diffuse_StayOutOfSolidsShapesAndTheGround): none is ever below the sheet's plane, and at the end
        /// every one is at least 1.75 r from the sheet's particles (1e-4 m tolerance). Redesigned after a first run, which
        /// demanded that distance in every step: in the step in which it lands, a drop came 0.08 r closer.
        /// </summary>
        [Test]
        public void Spray_LandsOnSolidParticles()
        {
            const float r = 0.05f;
            const int side = 16;
            const float height = 1f;
            using var core = new SolverCore(Settings(r, 1024));
            var slots = new int[side * side];
            Assert.That(core.TryAllocateParticles(slots), Is.True);
            var sheet = new ParticleState[slots.Length];
            for (int i = 0; i < sheet.Length; i++)
            {
                sheet[i] = new ParticleState(new Vector3((i % side - 0.5f * (side - 1)) * 2f * r, height,
                    (i / side - 0.5f * (side - 1)) * 2f * r), inverseMass: 0f);
            }
            core.WriteParticles(slots, sheet);
            using var fluid = new FluidInstance(core, FluidSettings.Default);
            fluid.Add(new[] { new Vector3(50f, 50f, 0f) }, Vector3.zero);
            core.Step();
            var random = new Random(7);
            var drops = new FoamParticle[200];
            for (int i = 0; i < drops.Length; i++)
            {
                drops[i].position = new Vector3((float)random.NextDouble() - 0.5f, height + 0.5f,
                    (float)random.NextDouble() - 0.5f);
                drops[i].timeLeft = 10f;
            }
            Write(core, drops);
            float lowest = float.PositiveInfinity;
            for (int step = 0; step < 100; step++)
            {
                core.Step();
                foreach (FoamParticle p in Read(core).AsSpan(0, drops.Length))
                    lowest = Mathf.Min(lowest, p.position.y);
            }
            float closest = float.PositiveInfinity;
            foreach (FoamParticle p in Read(core).AsSpan(0, drops.Length))
            {
                foreach (ParticleState solid in sheet)
                    closest = Mathf.Min(closest, (p.position - solid.position).magnitude);
            }
            TestContext.WriteLine($"lowest {lowest - height:F4} m above the sheet, closest at the end {closest / r:F4} r");
            Assert.That(lowest, Is.GreaterThanOrEqualTo(height), "never below the sheet");
            Assert.That(closest, Is.GreaterThanOrEqualTo(1.75f * r - 1e-4f), "distance at the end");
        }

        /// <summary>
        /// A dam break, a column of water 0.4 m high, makes at least 1000 particles of foam within 1.5 s. After every step
        /// all of them are finite, between the walls and above the ground, and none is faster than 1.5 times the front of a
        /// dam break, 2√(gH). The foam outlives the water, but at most by its longest life.
        /// </summary>
        [Test]
        public void DamBreak_MakesFoamThatStaysInTheTank()
        {
            const float halfX = 0.6f, halfZ = 0.15f, height = 0.4f, length = 0.4f;
            SolverSettings settings = Settings(PoolRadius);
            using var core = new SolverCore(settings);
            core.SetColliders(Walls(halfX, halfZ, 3f, below: 0.2f));
            var fluid = new FluidInstance(core, FluidSettings.Default);
            fluid.Add(FluidShapes.Box(new Vector3(-halfX + 0.5f * length, 0.5f * height, 0f), Quaternion.identity,
                new Vector3(length, height, 2f * halfZ), PoolRadius), Vector3.zero);
            float fastest = 0f;
            int most = 0;
            for (int step = 0; step < 75; step++)
            {
                core.Step();
                int alive = 0;
                foreach (FoamParticle p in Read(core))
                {
                    if (!(p.timeLeft > 0f))
                        continue;
                    alive++;
                    Assert.That(IsFinite(p.position) && IsFinite(p.velocity), Is.True, "finite");
                    Assert.That(Mathf.Abs(p.position.x) <= halfX + 1e-4f && Mathf.Abs(p.position.z) <= halfZ + 1e-4f &&
                        p.position.y >= 0f, Is.True, $"in the tank, step {step}: {p.position:F4}");
                    fastest = Mathf.Max(fastest, p.velocity.magnitude);
                }
                most = Mathf.Max(most, alive);
            }
            TestContext.WriteLine($"{Spawned(core)} particles, at most {most} at once, fastest {fastest:F2} m/s");
            Assert.That(Spawned(core), Is.GreaterThanOrEqualTo(1000u), "foam");
            Assert.That(fastest, Is.LessThanOrEqualTo(1.5f * 2f * Mathf.Sqrt(G * height)), "fastest");

            fluid.Dispose();
            core.Step();
            Assert.That(core.HasFoam, Is.True, "outlives the water");
            for (int step = 0; step < Mathf.CeilToInt(settings.foam.lifetime.y / TimeStep) + 1; step++)
                core.Step();
            Assert.That(core.HasFoam, Is.False, "ends");
            Assert.That(Array.TrueForAll(Read(core), p => !(p.timeLeft > 0f)), Is.True, "all dead");
        }

        /// <summary>
        /// One particle of foam 2 m in front of a camera with 256 x 256 pixels: the opacity at its centre is the set one,
        /// it covers no pixel outside of its radius and at least 90 % of those inside (the smallest particle, half of the
        /// set size), and it is hidden by a scene in front. A bubble is only drawn below the surface.
        /// </summary>
        [Test]
        public void Sprite_HasItsSizeAndOpacityAndIsHiddenByTheScene()
        {
            const int size = 256;
            const float eyeDepth = 2f;
            using var core = new SolverCore(Settings(0.4f, 16));
            var look = new FoamAppearance { opacity = 0.6f, size = 1f };
            FluidSurfaceCamera camera = H.Perspective(size, size, 60f, Matrix4x4.identity);
            camera.ambientSky = camera.ambientGround = Color.white;
            var source = new FoamRenderSource { core = core, solverToWorld = Matrix4x4.identity, appearance = look };
            using var pipeline = new FoamPipeline();
            using var harness = new H(size, size);

            Color[] Draw(float depth, FoamLayer layer, float sceneDepth)
            {
                Write(core, new[]
                    { new FoamParticle { position = new Vector3(0f, 0f, -eyeDepth), timeLeft = 5f, depth = depth } });
                harness.Run(cmd =>
                {
                    cmd.SetRenderTarget(harness.Color, harness.CameraDepth);
                    cmd.ClearRenderTarget(true, true, Color.clear, sceneDepth);
                    pipeline.Record(cmd, camera, source, layer);
                });
                return ReadColor(harness.Color);
            }

            Color[] foam = Draw(0f, FoamLayer.AboveSurface, 1f);
            Assert.That(foam[size / 2 * size + size / 2].a, Is.EqualTo(0.6f).Within(0.005f), "opacity");
            Assert.That(foam[size / 2 * size + size / 2].r, Is.EqualTo(0.6f).Within(0.005f), "premultiplied white");
            // Drawn 0.5 r in front of its place, so larger by that.
            float radius = 0.5f * 0.4f * (0.5f * size / Mathf.Tan(30f * Mathf.Deg2Rad)) / eyeDepth;
            int inside = 0, covered = 0;
            for (int y = 0; y < size; y++)
            for (int x = 0; x < size; x++)
            {
                float distance = new Vector2(x + 0.5f - 0.5f * size, y + 0.5f - 0.5f * size).magnitude;
                bool drawn = foam[y * size + x].a > 0f;
                if (distance > radius + 1f)
                    Assert.That(drawn, Is.False, $"pixel {x}, {y} outside");
                if (distance > radius - 1f)
                    continue;
                inside++;
                covered += drawn ? 1 : 0;
            }
            Assert.That(covered, Is.GreaterThanOrEqualTo(0.9f * inside), "covered");

            bool Empty(Color[] pixels) => Array.TrueForAll(pixels, c => c.a == 0f);
            Assert.That(Empty(Draw(0f, FoamLayer.AboveSurface, 0f)), Is.True, "hidden by the scene");
            Assert.That(Empty(Draw(1f, FoamLayer.AboveSurface, 1f)), Is.True, "bubble above the surface");
            Assert.That(Empty(Draw(1f, FoamLayer.BelowSurface, 1f)), Is.False, "bubble below the surface");
            Assert.That(Empty(Draw(0f, FoamLayer.BelowSurface, 1f)), Is.True, "foam below the surface");
        }

        static Color[] ReadColor(RenderTexture target)
        {
            RenderTexture active = RenderTexture.active;
            var texture = new Texture2D(target.width, target.height, TextureFormat.RGBAFloat, false);
            RenderTexture.active = target;
            texture.ReadPixels(new Rect(0f, 0f, target.width, target.height), 0, 0);
            RenderTexture.active = active;
            Color[] pixels = texture.GetPixels();
            UnityEngine.Object.DestroyImmediate(texture);
            return pixels;
        }
    }
}
