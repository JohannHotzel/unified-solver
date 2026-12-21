using System;
using System.Collections.Generic;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.Rendering;
using UnifiedSolver.Rendering;
using H = UnifiedSolver.Tests.FluidRenderHarness;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Tests of the smoke rendering of phase 8 (Flex §7.2.4): the back-to-front sort, the light-space bounds of the
    /// shadow map, the transmission of the light through the smoke, and the sprites with their growth, fading and
    /// soft edges against the scene. Every bound was fixed before the first run.
    /// </summary>
    public class SmokeRenderingTests
    {
        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        static SolverSettings Settings(int maxDiffuseParticles, float particleRadius) => new()
        {
            timeStep = 1f / 60f,
            substeps = 1,
            iterations = 1,
            maxParticles = 16,
            maxDiffuseParticles = maxDiffuseParticles,
            particleRadius = particleRadius,
            gravity = Vector3.zero,
            groundPlane = false,
        };

        static SmokeRenderSource Source(SolverCore core, SmokeSettings settings, Matrix4x4 solverToWorld) => new()
        {
            core = core,
            solverToWorld = solverToWorld,
            settings = settings,
        };

        static void RecordLight(SmokePipeline pipeline, FluidSurfaceCamera camera, SmokeRenderSource source)
        {
            using var cmd = new CommandBuffer { name = "SmokeRenderingTests" };
            pipeline.RecordLight(cmd, camera, source, 0);
            Graphics.ExecuteCommandBuffer(cmd);
        }

        /// <summary>The float that Smoke.compute stored as an ordered unsigned integer (FloatFromOrdered).</summary>
        static float FloatFromOrdered(uint u) =>
            BitConverter.Int32BitsToSingle((int)((u & 0x80000000u) != 0 ? u & 0x7fffffffu : ~u));

        /// <summary>
        /// NaN as an infinite error: NUnit orders NaN below every number, so a NaN would pass an upper bound.
        /// </summary>
        static double Finite(double error) => double.IsNaN(error) ? double.PositiveInfinity : error;

        static D3 World(Matrix4x4 m, Vector3 p) => new(
            m.m00 * (double)p.x + m.m01 * (double)p.y + m.m02 * (double)p.z + m.m03,
            m.m10 * (double)p.x + m.m11 * (double)p.y + m.m12 * (double)p.z + m.m13,
            m.m20 * (double)p.x + m.m21 * (double)p.y + m.m22 * (double)p.z + m.m23);

        static double EyeDepth(Matrix4x4 view, D3 w) =>
            -(view.m20 * w.x + view.m21 * w.y + view.m22 * w.z + view.m23);

        // R1 and R2: a camera looking down at the origin, the solver moved and turned against the world, and a ring of
        // 3000 of which 2500 were emitted at random in a 4 m box around the view axis, starting behind the camera.
        // Every fifth emitted particle is dead, and so are the 500 entries never written.
        const int RingCapacity = 3000;
        const int RingEmitted = 2500;

        static readonly Matrix4x4 RingSolverToWorld =
            Matrix4x4.TRS(new Vector3(0.2f, -0.1f, 0.3f), Quaternion.Euler(10f, 20f, 5f), Vector3.one);

        static FluidSurfaceCamera RingCamera()
        {
            var position = new Vector3(0.4f, 0.3f, 2.5f);
            FluidSurfaceCamera camera = H.Perspective(256, 256, 60f, H.LookAt(position, Vector3.zero, Vector3.up));
            camera.lightDirection = new Vector3(0.3f, 0.8f, 0.5f).normalized;
            camera.lightColor = Color.white;
            return camera;
        }

        static DiffuseParticle[] RandomRing()
        {
            var random = new System.Random(5);
            var position = new Vector3(0.4f, 0.3f, 2.5f);
            Vector3 center = position + 1.5f * (Vector3.zero - position).normalized;
            Matrix4x4 worldToSolver = RingSolverToWorld.inverse;
            var ring = new DiffuseParticle[RingCapacity];
            for (int i = 0; i < RingEmitted; i++)
            {
                var u = new Vector3((float)random.NextDouble(), (float)random.NextDouble(), (float)random.NextDouble());
                Vector3 world = center + 4f * (u - 0.5f * Vector3.one);
                float age = i % 5 == 4 ? 10f : 9.9f * (float)random.NextDouble();
                ring[i] = new DiffuseParticle(worldToSolver.MultiplyPoint3x4(world), Vector3.zero, 10f, age);
            }
            return ring;
        }

        /// <summary>
        /// Writes the ring into the solver's pool directly: no step, so dead entries can sit among live ones.
        /// </summary>
        static void SetRing(SolverCore core, DiffuseParticle[] ring) => core.DiffuseBuffer.SetData(ring);

        /// <summary>
        /// R1: the first M sorted entries are exactly the M live particles in front of the camera, each once, their eye
        /// depths (on the CPU) never rising by more than 1e-5 m from one entry to the next, so the sprites are drawn
        /// back to front; every other entry holds the hidden key.
        /// </summary>
        [Test]
        public void Sort_LiveParticlesInFrontOfTheCameraBackToFront()
        {
            using var core = new SolverCore(Settings(RingCapacity, 0.05f));
            DiffuseParticle[] ring = RandomRing();
            SetRing(core, ring);
            FluidSurfaceCamera camera = RingCamera();
            using var pipeline = new SmokePipeline();
            RecordLight(pipeline, camera, Source(core, new SmokeSettings(), RingSolverToWorld));

            SmokePipeline.Buffers b = pipeline.BuffersOf(0);
            var pairs = new uint[2 * b.sortCount];
            b.sortPairs.GetData(pairs);

            var eye = new double[RingCapacity];
            var front = new HashSet<int>();
            int alive = 0;
            for (int i = 0; i < RingCapacity; i++)
            {
                if (!ring[i].IsAlive)
                    continue;
                alive++;
                eye[i] = EyeDepth(camera.view, World(RingSolverToWorld, ring[i].position));
                if (eye[i] > camera.near)
                    front.Add(i);
            }
            int m = front.Count;
            var seen = new HashSet<int>();
            int wrong = 0, duplicates = 0, notHidden = 0;
            double maxRise = double.NegativeInfinity;
            int previous = -1;
            for (int k = 0; k < b.sortCount; k++)
            {
                uint key = pairs[2 * k];
                int index = (int)pairs[2 * k + 1];
                if (k >= m)
                {
                    if (key != SmokePipeline.HiddenKey)
                        notHidden++;
                    continue;
                }
                if (key == SmokePipeline.HiddenKey || !front.Contains(index))
                {
                    wrong++;
                    continue;
                }
                if (!seen.Add(index))
                    duplicates++;
                if (previous >= 0)
                    maxRise = Math.Max(maxRise, eye[index] - eye[previous]);
                previous = index;
            }
            Debug.Log($"Sort: {m} drawn of {alive} alive ({RingEmitted} emitted, ring {RingCapacity}, " +
                $"{b.sortCount} sorted), wrong {wrong}, duplicates {duplicates}, " +
                $"visible after the drawn {notHidden}, " +
                $"largest rise of the eye depth {maxRise:E2} m");
            Assert.That(m, Is.GreaterThan(1500).And.LessThan(alive), "setup: some live particles behind the camera");
            Assert.That(wrong, Is.Zero, "R1: drawn entries that are not live particles in front of the camera");
            Assert.That(duplicates, Is.Zero, "R1: drawn twice");
            Assert.That(seen.Count, Is.EqualTo(m), "R1: every live particle in front of the camera drawn");
            Assert.That(notHidden, Is.Zero, "R1: entries after the drawn ones hidden");
            Assert.That(maxRise, Is.LessThanOrEqualTo(1e-5), "R1: back to front");
        }

        /// <summary>
        /// R2: the light-space bounds the shadow map covers are the minimum and maximum of the live particles'
        /// coordinates along the light's axes, within 1e-5 m, the particles behind the camera included.
        /// </summary>
        [Test]
        public void LightBounds_CoverTheLiveParticles()
        {
            using var core = new SolverCore(Settings(RingCapacity, 0.05f));
            DiffuseParticle[] ring = RandomRing();
            SetRing(core, ring);
            FluidSurfaceCamera camera = RingCamera();
            using var pipeline = new SmokePipeline();
            RecordLight(pipeline, camera, Source(core, new SmokeSettings(), RingSolverToWorld));
            var bounds = new uint[6];
            pipeline.BuffersOf(0).lightBounds.GetData(bounds);

            SmokePipeline.LightBasis(camera, out Vector3 right, out Vector3 up, out Vector3 forward);
            var axes = new D3[] { right, up, forward };
            var lo = new double[] { double.MaxValue, double.MaxValue, double.MaxValue };
            var hi = new double[] { double.MinValue, double.MinValue, double.MinValue };
            foreach (DiffuseParticle p in ring)
            {
                if (!p.IsAlive)
                    continue;
                D3 world = World(RingSolverToWorld, p.position);
                for (int c = 0; c < 3; c++)
                {
                    double value = D3.Dot(world, axes[c]);
                    lo[c] = Math.Min(lo[c], value);
                    hi[c] = Math.Max(hi[c], value);
                }
            }
            double maxError = 0.0;
            for (int c = 0; c < 3; c++)
            {
                foreach (double error in new[] { FloatFromOrdered(bounds[c]) - lo[c],
                    FloatFromOrdered(bounds[3 + c]) - hi[c] })
                    maxError = Math.Max(maxError, Finite(Math.Abs(error)));
            }
            Debug.Log($"Light bounds: u {FloatFromOrdered(bounds[0]):F4}..{FloatFromOrdered(bounds[3]):F4} " +
                $"({lo[0]:F4}..{hi[0]:F4}), v {FloatFromOrdered(bounds[1]):F4}..{FloatFromOrdered(bounds[4]):F4} " +
                $"({lo[1]:F4}..{hi[1]:F4}), w {FloatFromOrdered(bounds[2]):F4}..{FloatFromOrdered(bounds[5]):F4} " +
                $"({lo[2]:F4}..{hi[2]:F4}) m, " +
                $"raw {string.Join(" ", Array.ConvertAll(bounds, x => x.ToString("x8")))}, " +
                $"largest error {maxError:E2} m");
            Assert.That(maxError, Is.LessThanOrEqualTo(1e-5), "R2: light bounds");
        }

        /// <summary>
        /// R3: a column of 8 particles 2 cm apart along the light and one 1 m to the side, extinction 10/m. The light
        /// reaching column particle k has passed 2 k cm of smoke: T = e^(−0.2 k) within 1e-4. The lone particle is lit
        /// fully, T = 1 within 1e-6.
        /// </summary>
        [Test]
        public void Transmission_FallsExponentiallyThroughTheSmoke()
        {
            using var core = new SolverCore(Settings(64, 0.05f));
            var settings = new SmokeSettings { extinction = 10f };
            FluidSurfaceCamera camera = RingCamera();
            SmokePipeline.LightBasis(camera, out Vector3 right, out _, out Vector3 forward);
            var start = new Vector3(0.1f, 0.2f, -0.3f);
            var particles = new DiffuseParticle[9];
            for (int k = 0; k < 8; k++)
                particles[k] = new DiffuseParticle(start + 0.02f * k * forward, Vector3.zero, 10f);
            particles[8] = new DiffuseParticle(start + right, Vector3.zero, 10f);
            core.EmitDiffuseParticles(particles);
            core.Simulate(0f);
            using var pipeline = new SmokePipeline();
            RecordLight(pipeline, camera, Source(core, settings, Matrix4x4.identity));

            var light = new float[core.DiffuseParticleCapacity];
            pipeline.BuffersOf(0).light.GetData(light);
            var ring = new DiffuseParticle[core.DiffuseParticleCapacity];
            core.ReadDiffuseParticles(ring);
            var transmission = new double[particles.Length];
            for (int k = 0; k < particles.Length; k++)
            {
                int index = Array.FindIndex(ring, p => p.IsAlive && p.position == particles[k].position);
                Assert.That(index, Is.GreaterThanOrEqualTo(0), $"setup: particle {k} in the ring");
                transmission[k] = light[index];
            }
            double columnError = 0.0;
            for (int k = 0; k < 8; k++)
                columnError = Math.Max(columnError, Finite(Math.Abs(transmission[k] - Math.Exp(-10.0 * 0.02 * k))));
            double loneError = Finite(Math.Abs(transmission[8] - 1.0));
            string column = string.Join(", ", Array.ConvertAll(transmission, t => t.ToString("F4")));
            Debug.Log($"Transmission: column {column}" +
                $", largest error {columnError:E2}, lone particle error {loneError:E2}");
            Assert.That(columnError, Is.LessThanOrEqualTo(1e-4), "R3: column");
            Assert.That(loneError, Is.LessThanOrEqualTo(1e-6), "R3: lone particle");
        }

        // R4 and R5: one particle 2 m in front of a perspective camera of 256 x 256 pixels.
        const int SpriteSize = 256;
        const float SpriteParticleRadius = 0.1f;
        const float SpriteDepth = 2f;

        static SmokeSettings SpriteSettings() => new()
        {
            color = new Color(0.8f, 0.6f, 0.4f),
            opacity = 0.5f,
            size = 2f,
            growth = 3f,
            extinction = 10f,
            softness = 1f,
        };

        static FluidSurfaceCamera SpriteCamera()
        {
            FluidSurfaceCamera camera = H.Perspective(SpriteSize, SpriteSize, 60f, Matrix4x4.identity);
            camera.lightDirection = new Vector3(0.3f, 0.8f, 0.5f).normalized;
            camera.lightColor = new Color(0.7f, 0.63f, 0.56f);
            camera.ambientSky = new Color(0.3f, 0.35f, 0.4f);
            camera.ambientGround = new Color(0.1f, 0.1f, 0.08f);
            return camera;
        }

        /// <summary>Draws the particle of age fraction <paramref name="age"/> over the camera target.</summary>
        static void DrawSprite(H harness, SmokeSettings settings, FluidSurfaceCamera camera, float age, bool clearColor)
        {
            using var core = new SolverCore(Settings(16, SpriteParticleRadius));
            core.EmitDiffuseParticles(new[]
                { new DiffuseParticle(new Vector3(0f, 0f, -SpriteDepth), Vector3.zero, 10f, 10f * age) });
            core.Simulate(0f);
            using var pipeline = new SmokePipeline();
            var sources = new List<SmokeRenderSource> { Source(core, settings, Matrix4x4.identity) };
            var accumulation = new RenderTexture(SpriteSize, SpriteSize,
                UnityEngine.Experimental.Rendering.GraphicsFormat.R16G16B16A16_SFloat,
                UnityEngine.Experimental.Rendering.GraphicsFormat.None) { filterMode = FilterMode.Bilinear };
            accumulation.Create();
            try
            {
                harness.Run(cmd =>
                {
                    if (clearColor)
                    {
                        cmd.SetRenderTarget(harness.Color);
                        cmd.ClearRenderTarget(false, true, Color.clear);
                    }
                    pipeline.Record(cmd, camera, harness.Color, harness.SceneDepth, accumulation, SpriteSize,
                        SpriteSize, sources);
                });
            }
            finally
            {
                accumulation.Release();
                UnityEngine.Object.DestroyImmediate(accumulation);
            }
        }

        static float Half(ushort[] raw, int x, int y, int channel) =>
            Mathf.HalfToFloat(raw[4 * (y * SpriteSize + x) + channel]);

        static bool IsZero(ushort[] raw, int x, int y)
        {
            int i = 4 * (y * SpriteSize + x);
            return raw[i] == 0 && raw[i + 1] == 0 && raw[i + 2] == 0 && raw[i + 3] == 0;
        }

        /// <summary>
        /// R4: at age fractions 0 and 0.5, the centre of the sprite has the opacity o0 (1 − a) within 0.01 and the
        /// colour albedo (ambient + light) within 0.01 (a lone particle is lit fully); along the centre row it covers
        /// the projected radius r0 (1 + (growth − 1) a) within 1.5 px; every pixel farther from the centre than that
        /// radius + 2 px is bit for bit the background.
        /// </summary>
        [Test]
        public void Sprite_GrowsAndFadesWithAge()
        {
            SmokeSettings settings = SpriteSettings();
            FluidSurfaceCamera camera = SpriteCamera();
            Color albedo = settings.color.linear;
            Color ambient = 0.5f * (camera.ambientSky + camera.ambientGround);
            var expected = new Vector3(albedo.r * (ambient.r + camera.lightColor.r),
                albedo.g * (ambient.g + camera.lightColor.g), albedo.b * (ambient.b + camera.lightColor.b));
            const int c = SpriteSize / 2;
            foreach (float a in new[] { 0f, 0.5f })
            {
                using var harness = new H(SpriteSize, SpriteSize);
                harness.SetSceneDepth(camera);
                DrawSprite(harness, settings, camera, a, clearColor: true);
                ushort[] raw = H.ReadRawHalf4(harness.Color);

                float alpha = Half(raw, c, c, 3);
                var color = new Vector3(Half(raw, c, c, 0), Half(raw, c, c, 1), Half(raw, c, c, 2)) / alpha;
                double radius = settings.size * SpriteParticleRadius * (1.0 + (settings.growth - 1.0) * a);
                double radiusPixels = radius * camera.projection.m00 / SpriteDepth * (SpriteSize / 2.0);
                int first = -1, last = -1;
                for (int x = 0; x < SpriteSize; x++)
                {
                    if (IsZero(raw, x, c))
                        continue;
                    if (first < 0)
                        first = x;
                    last = x;
                }
                double covered = first < 0 ? 0.0 : (last - first + 1) / 2.0;
                int outside = 0, changedOutside = 0;
                for (int y = 0; y < SpriteSize; y++)
                for (int x = 0; x < SpriteSize; x++)
                {
                    double dx = x + 0.5 - c, dy = y + 0.5 - c;
                    if (Math.Sqrt(dx * dx + dy * dy) <= radiusPixels + 2.0)
                        continue;
                    outside++;
                    if (!IsZero(raw, x, y))
                        changedOutside++;
                }
                Debug.Log($"Sprite at age {a}: centre alpha {alpha:F4} (expected {settings.opacity * (1f - a):F4}), " +
                    $"colour {color.x:F4}, {color.y:F4}, {color.z:F4} (expected {expected.x:F4}, {expected.y:F4}, " +
                    $"{expected.z:F4}), covered radius {covered:F1} px (projected {radiusPixels:F2} px), " +
                    $"{changedOutside} of {outside} pixels outside changed");
                Assert.That(alpha, Is.EqualTo(settings.opacity * (1f - a)).Within(0.01f), $"R4: centre alpha at {a}");
                Assert.That(Finite((color - expected).magnitude), Is.LessThanOrEqualTo(0.01),
                    $"R4: centre colour at {a}");
                Assert.That(covered, Is.EqualTo(radiusPixels).Within(1.5), $"R4: covered radius at {a}");
                Assert.That(changedOutside, Is.Zero, $"R4: pixels outside the sprite at {a}");
            }
        }

        /// <summary>
        /// R5: with an opaque plane a quarter of the soft distance behind the particle, the centre's opacity is a
        /// quarter of o0, within 0.01; with the plane as far in front of it, the target stays bit for bit as it was.
        /// </summary>
        [Test]
        public void Sprite_FadesIntoTheScene()
        {
            SmokeSettings settings = SpriteSettings();
            FluidSurfaceCamera camera = SpriteCamera();
            double soft = settings.softness * settings.size * SpriteParticleRadius;
            const int c = SpriteSize / 2;
            using var harness = new H(SpriteSize, SpriteSize);

            harness.SetSceneDepth(camera, (_, _) => SpriteDepth + 0.25 * soft);
            DrawSprite(harness, settings, camera, 0f, clearColor: true);
            float behind = Half(H.ReadRawHalf4(harness.Color), c, c, 3);

            // A pattern in the camera target, then the plane in front of the particle.
            var pattern = new Texture2D(SpriteSize, SpriteSize,
                UnityEngine.Experimental.Rendering.GraphicsFormat.R16G16B16A16_SFloat,
                UnityEngine.Experimental.Rendering.TextureCreationFlags.None);
            var pixels = new ushort[SpriteSize * SpriteSize * 4];
            for (int y = 0; y < SpriteSize; y++)
            for (int x = 0; x < SpriteSize; x++)
            {
                int i = 4 * (y * SpriteSize + x);
                pixels[i] = Mathf.FloatToHalf((x % 17) / 16f);
                pixels[i + 1] = Mathf.FloatToHalf((y % 13) / 12f);
                pixels[i + 2] = Mathf.FloatToHalf(((x + y) % 7) / 6f);
                pixels[i + 3] = Mathf.FloatToHalf((x % 3) / 2f);
            }
            pattern.SetPixelData(pixels, 0);
            pattern.Apply(false, false);
            Graphics.CopyTexture(pattern, harness.Color);
            UnityEngine.Object.DestroyImmediate(pattern);
            harness.SetSceneDepth(camera, (_, _) => SpriteDepth - 0.25 * soft);
            DrawSprite(harness, settings, camera, 0f, clearColor: false);
            ushort[] result = H.ReadRawHalf4(harness.Color);
            int changed = 0;
            for (int i = 0; i < result.Length; i += 4)
            {
                if (result[i] != pixels[i] || result[i + 1] != pixels[i + 1] || result[i + 2] != pixels[i + 2] ||
                    result[i + 3] != pixels[i + 3])
                    changed++;
            }
            Debug.Log($"Soft fade: centre alpha {behind:F4} with the plane behind (expected " +
                $"{0.25f * settings.opacity:F4}), {changed} pixels changed with the plane in front");
            Assert.That(behind, Is.EqualTo(0.25f * settings.opacity).Within(0.01f), "R5: plane behind");
            Assert.That(changed, Is.Zero, "R5: plane in front");
        }
    }
}
