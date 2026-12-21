using System;
using System.Collections.Generic;
using System.Linq;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.Rendering;
using UnifiedSolver.Rendering;
using static UnifiedSolver.Tests.FluidTestUtility;
using H = UnifiedSolver.Tests.FluidRenderHarness;

namespace UnifiedSolver.Tests
{
    /// <summary>
    /// Acceptance tests of phase 7 (fluid rendering). Every bound was fixed before the first run (ROADMAP, phase 7).
    /// </summary>
    public class FluidRenderingTests
    {
        [SetUp]
        public void RequireComputeShaders() => SolverTestUtility.RequireComputeShaders();

        static SolverSettings StaticSettings(float particleRadius, int maxParticles) => new()
        {
            timeStep = 1f / 240f,
            substeps = 1,
            iterations = 1,
            maxParticles = maxParticles,
            particleRadius = particleRadius,
            gravity = Vector3.zero,
            groundPlane = false,
        };

        static int FluidPhase => ParticlePhase.Make(3, ParticlePhase.Fluid);

        static int[] AddParticles(SolverCore core, IReadOnlyList<Vector3> positions, int phase)
        {
            int[] slots = SolverTestUtility.Allocate(core, positions.Count);
            var states = new ParticleState[positions.Count];
            for (int i = 0; i < positions.Count; i++)
                states[i] = new ParticleState(positions[i], 1f, phase);
            core.WriteParticles(slots, states);
            return slots;
        }

        static Vector4[] ComputeEllipsoids(SolverCore core, FluidSurfaceSettings settings, out FluidAnisotropy anisotropy)
        {
            anisotropy = new FluidAnisotropy();
            using var cmd = new CommandBuffer();
            anisotropy.Record(cmd, core, settings);
            Graphics.ExecuteCommandBuffer(cmd);
            var result = new Vector4[core.ParticleCapacity * FluidAnisotropy.Stride];
            anisotropy.Ellipsoids.GetData(result);
            return result;
        }

        static Vector4[] ComputeEllipsoids(SolverCore core, FluidSurfaceSettings settings)
        {
            Vector4[] result = ComputeEllipsoids(core, settings, out FluidAnisotropy anisotropy);
            anisotropy.Dispose();
            return result;
        }

        static List<FluidSurfaceSource> Sources(SolverCore core, GraphicsBuffer ellipsoids, FluidSurfaceSettings settings)
        {
            return new List<FluidSurfaceSource>
            {
                new()
                {
                    core = core,
                    ellipsoids = ellipsoids,
                    solverToWorld = Matrix4x4.identity,
                    settings = settings,
                },
            };
        }

        // ---------------------------------------------------------------------------------------------------------
        // Anisotropy
        // ---------------------------------------------------------------------------------------------------------

        /// <summary>
        /// Acceptance 1: the kernels of FluidAnisotropy.compute against a double-precision CPU version of Yu &amp; Turk
        /// Eq. 6–15 over all fluid particles within R, for a jittered block (±0.3r), a jittered sheet, a line and
        /// isolated particles. Centres within 1e-4 r, M Mᵀ within a relative Frobenius error of 1e-3, every particle.
        /// Particles with a neighbour within 1e-4 R of the radius are skipped and counted. The regularization of the
        /// density constraint is at its maximum so the one step that builds the neighbour lists barely moves the
        /// particles; the reference uses the positions after it.
        /// </summary>
        [Test]
        public void Anisotropy_MatchesCpuReference()
        {
            const float r = 0.05f;
            SolverSettings solverSettings = StaticSettings(r, 4096);
            solverSettings.fluidRelaxation = SolverSettings.MaxFluidRelaxation;
            using var core = new SolverCore(solverSettings);
            var rng = new System.Random(7);
            float Jitter() => (float)(rng.NextDouble() * 2.0 - 1.0) * 0.3f * r;
            var positions = new List<Vector3>();
            for (int z = 0; z < 10; z++)
            for (int y = 0; y < 6; y++)
            for (int x = 0; x < 10; x++)
                positions.Add(new Vector3(x, y, z) * (2f * r) + new Vector3(Jitter(), Jitter(), Jitter()));
            for (int z = 0; z < 10; z++)
            for (int x = 0; x < 10; x++)
                positions.Add(new Vector3(x * 2f * r, 2f, z * 2f * r) + new Vector3(Jitter(), Jitter(), Jitter()));
            for (int k = 0; k < 8; k++)
                positions.Add(new Vector3(-2f, 0.5f + k * 2f * r, 0f));
            for (int k = 0; k < 5; k++)
                positions.Add(new Vector3(3f + k, -1f, 2f));
            int[] slots = AddParticles(core, positions, FluidPhase);
            core.Step();

            var particles = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(particles);
            var after = new D3[positions.Count];
            double moved = 0.0;
            for (int i = 0; i < positions.Count; i++)
            {
                after[i] = particles[slots[i]].position;
                moved = Math.Max(moved, (after[i] - (D3)positions[i]).Length);
            }
            TestContext.WriteLine($"largest displacement in the step: {moved / r:F4} r");
            Assert.That(moved, Is.LessThan(0.25 * r), "precondition: the neighbour lists must cover every pair");

            var settings = new FluidSurfaceSettings { smoothing = 0.5f };
            Vector4[] gpu = ComputeEllipsoids(core, settings);

            double radius = solverSettings.FluidKernelRadius;
            double sigma0 = FluidSurfaceMath.Lattice.Sigma0 * r * r;
            double interior = FluidSurfaceMath.InteriorRadius(settings.smoothing, settings.maxAnisotropy) * r;
            int compared = 0, skipped = 0, failedCentre = 0, failedShape = 0;
            double worstCentre = 0.0, worstShape = 0.0;
            for (int i = 0; i < positions.Count; i++)
            {
                D3 xi = after[i];
                double weightSum = 1.0;
                D3 first = new(0, 0, 0);
                var s = new double[3, 3];
                int neighbors = 0;
                bool borderline = false;
                for (int j = 0; j < positions.Count; j++)
                {
                    if (j == i)
                        continue;
                    D3 d = after[j] - xi;
                    double distance = d.Length;
                    if (Math.Abs(distance - radius) < 1e-4 * radius)
                        borderline = true;
                    if (distance >= radius)
                        continue;
                    double q = distance / radius;
                    double w = 1.0 - q * q * q;
                    weightSum += w;
                    first += w * d;
                    AddOuter(s, d, w);
                    neighbors++;
                }
                if (borderline)
                {
                    skipped++;
                    continue;
                }

                D3 mean = first / weightSum;
                D3 centre = xi + settings.smoothing * mean;
                var expected = new double[3, 3];
                double isolated = settings.isolatedRadius * r;
                bool sphere = neighbors <= settings.isolatedNeighbors;
                if (!sphere)
                {
                    var c = new double[3, 3];
                    for (int a = 0; a < 3; a++)
                    for (int b = 0; b < 3; b++)
                        c[a, b] = s[a, b] / weightSum - Component(mean, a) * Component(mean, b);
                    SymmetricEigen(c, out double[] sigma, out D3[] axes);
                    if (sigma[0] > 1e-8 * radius * radius)
                    {
                        for (int k = 0; k < 3; k++)
                        {
                            double clamped = Math.Max(sigma[k], sigma[0] / settings.maxAnisotropy);
                            double radiusK = interior * clamped / sigma0;
                            AddOuter(expected, axes[k], radiusK * radiusK);
                        }
                    }
                    else
                    {
                        sphere = true;
                    }
                }
                if (sphere)
                {
                    for (int a = 0; a < 3; a++)
                        expected[a, a] = isolated * isolated;
                }

                int slot = slots[i];
                D3 gpuCentre = (Vector3)gpu[slot * 4];
                var actual = new double[3, 3];
                for (int k = 1; k <= 3; k++)
                    AddOuter(actual, (Vector3)gpu[slot * 4 + k], 1.0);
                double centreError = (gpuCentre - centre).Length / r;
                double shapeError = Frobenius(actual, expected, out double norm) / norm;
                worstCentre = Math.Max(worstCentre, centreError);
                worstShape = Math.Max(worstShape, shapeError);
                if (gpu[slot * 4].w < 0.5f || !(centreError <= 1e-4))
                    failedCentre++;
                if (!(shapeError <= 1e-3))
                    failedShape++;
                compared++;
            }

            TestContext.WriteLine($"{compared} particles compared, {skipped} skipped (neighbour at the radius); " +
                $"worst centre error {worstCentre:E2} r, worst M Mᵀ error {worstShape:E2}");
            Assert.That(compared, Is.GreaterThan(positions.Count * 9 / 10), "too many particles skipped");
            Assert.That(failedCentre, Is.Zero, "centres off by more than 1e-4 r");
            Assert.That(failedShape, Is.Zero, "M Mᵀ off by more than 1e-3");
        }

        /// <summary>
        /// Acceptance 2: kernels on the rest lattice. A block of 12³ particles, a single-layer sheet of 16 × 16 and an
        /// isolated particle, at rest (one step without gravity builds the neighbour lists and moves nothing).
        ///  - interior particles (two spacings from every face): radii equal within 1 % and equal to the interior
        ///    radius within 1 %, centres moved by at most 1e-3 r;
        ///  - particles at the centre of a face: short axis within 5° of the normal, largest over smallest radius ≥ 2,
        ///    with λ = 0.9 a centre shift inwards of at most 9λR/28 (Yu &amp; Turk Appendix A), and with the default
        ///    settings the outer end at the particle centre + r within 1e-3 r;
        ///  - sheet: short axis within 5° of the normal, largest over smallest radius = k_r within 1 %;
        ///  - isolated particle: radius = the isolated radius within 0.1 %.
        /// </summary>
        [Test]
        public void Anisotropy_LatticeShapes()
        {
            const float r = 0.05f;
            const float d = 2f * r;
            const int n = 12;
            const int sheetSize = 16;
            using var core = new SolverCore(StaticSettings(r, 4096));
            var positions = new List<Vector3>();
            for (int z = 0; z < n; z++)
            for (int y = 0; y < n; y++)
            for (int x = 0; x < n; x++)
                positions.Add(new Vector3(x, y, z) * d);
            int sheetStart = positions.Count;
            var sheetOrigin = new Vector3(0f, 3f, 0f);
            for (int z = 0; z < sheetSize; z++)
            for (int x = 0; x < sheetSize; x++)
                positions.Add(sheetOrigin + new Vector3(x, 0f, z) * d);
            int isolatedIndex = positions.Count;
            positions.Add(new Vector3(5f, 5f, 5f));
            int[] slots = AddParticles(core, positions, FluidPhase);
            core.Step();

            var particles = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(particles);
            float moved = 0f;
            for (int i = 0; i < positions.Count; i++)
                moved = Mathf.Max(moved, Vector3.Distance(particles[slots[i]].position, positions[i]));
            TestContext.WriteLine($"largest displacement in the step: {moved / r:E2} r");
            Assert.That(moved, Is.LessThanOrEqualTo(1e-4f * r), "precondition: the lattice must stay at rest");

            var settings = new FluidSurfaceSettings();
            Vector4[] e = ComputeEllipsoids(core, settings);
            float interior = (float)FluidSurfaceMath.InteriorRadius(settings.smoothing, settings.maxAnisotropy) * r;
            float[] Radii(int i)
            {
                int slot = slots[i];
                return new[] { ((Vector3)e[slot * 4 + 1]).magnitude, ((Vector3)e[slot * 4 + 2]).magnitude,
                    ((Vector3)e[slot * 4 + 3]).magnitude };
            }
            Vector3 ShortAxis(int i)
            {
                float[] radii = Radii(i);
                int k = Array.IndexOf(radii, radii.Min());
                return ((Vector3)e[slots[i] * 4 + 1 + k]).normalized;
            }
            float OuterEnd(int i, Vector3 normal)
            {
                int slot = slots[i];
                float extent = 0f;
                for (int k = 1; k <= 3; k++)
                    extent += Mathf.Pow(Vector3.Dot((Vector3)e[slot * 4 + k], normal), 2f);
                return Vector3.Dot((Vector3)e[slot * 4], normal) + Mathf.Sqrt(extent);
            }
            int Index(int x, int y, int z) => (z * n + y) * n + x;

            // Interior.
            float worstEqual = 0f, worstInterior = 0f, worstShift = 0f;
            for (int z = 2; z < n - 2; z++)
            for (int y = 2; y < n - 2; y++)
            for (int x = 2; x < n - 2; x++)
            {
                int i = Index(x, y, z);
                float[] radii = Radii(i);
                worstEqual = Mathf.Max(worstEqual, radii.Max() / radii.Min() - 1f);
                foreach (float radius in radii)
                    worstInterior = Mathf.Max(worstInterior, Mathf.Abs(radius / interior - 1f));
                worstShift = Mathf.Max(worstShift, Vector3.Distance(e[slots[i] * 4], positions[i]) / r);
            }

            // Face centres: the six faces, two spacings from their edges.
            var faces = new List<(int index, Vector3 normal)>();
            for (int a = 2; a < n - 2; a++)
            for (int b = 2; b < n - 2; b++)
            {
                faces.Add((Index(a, b, 0), Vector3.back));
                faces.Add((Index(a, b, n - 1), Vector3.forward));
                faces.Add((Index(a, 0, b), Vector3.down));
                faces.Add((Index(a, n - 1, b), Vector3.up));
                faces.Add((Index(0, a, b), Vector3.left));
                faces.Add((Index(n - 1, a, b), Vector3.right));
            }
            float worstFaceAngle = 0f, smallestFaceRatio = float.MaxValue, worstEnd = 0f;
            foreach ((int i, Vector3 normal) in faces)
            {
                float angle = Vector3.Angle(ShortAxis(i), normal);
                worstFaceAngle = Mathf.Max(worstFaceAngle, Mathf.Min(angle, 180f - angle));
                float[] radii = Radii(i);
                smallestFaceRatio = Mathf.Min(smallestFaceRatio, radii.Max() / radii.Min());
                float physical = Vector3.Dot(positions[i], normal) + r;
                worstEnd = Mathf.Max(worstEnd, Mathf.Abs(OuterEnd(i, normal) - physical) / r);
            }

            // Sheet interior.
            float worstSheetAngle = 0f, worstSheetRatio = 0f;
            for (int z = 2; z < sheetSize - 2; z++)
            for (int x = 2; x < sheetSize - 2; x++)
            {
                int i = sheetStart + z * sheetSize + x;
                float angle = Vector3.Angle(ShortAxis(i), Vector3.up);
                worstSheetAngle = Mathf.Max(worstSheetAngle, Mathf.Min(angle, 180f - angle));
                float[] radii = Radii(i);
                worstSheetRatio = Mathf.Max(worstSheetRatio,
                    Mathf.Abs(radii.Max() / radii.Min() / settings.maxAnisotropy - 1f));
            }

            // Isolated particle.
            float worstIsolated = 0f;
            foreach (float radius in Radii(isolatedIndex))
                worstIsolated = Mathf.Max(worstIsolated, Mathf.Abs(radius / (settings.isolatedRadius * r) - 1f));

            // The paper's smoothing: the inward shift of face centres (Yu & Turk Appendix A).
            var paper = new FluidSurfaceSettings { smoothing = 0.9f };
            Vector4[] smoothed = ComputeEllipsoids(core, paper);
            float worstInward = 0f;
            foreach ((int i, Vector3 normal) in faces)
                worstInward = Mathf.Max(worstInward, -Vector3.Dot((Vector3)smoothed[slots[i] * 4] - positions[i], normal));
            float inwardBound = 9f * paper.smoothing * core.Settings.FluidKernelRadius / 28f;

            TestContext.WriteLine($"interior radius {interior / r:F4} r: radii differ by {worstEqual:P3}, from the " +
                $"interior radius by {worstInterior:P3}; centre shift {worstShift:E2} r");
            TestContext.WriteLine($"faces: short axis within {worstFaceAngle:F3}°, smallest ratio {smallestFaceRatio:F3}, " +
                $"outer end off the physical surface by {worstEnd:E2} r; λ = 0.9 moves the centre inwards by " +
                $"{worstInward / r:F3} r (bound {inwardBound / r:F3} r)");
            TestContext.WriteLine($"sheet: short axis within {worstSheetAngle:F3}°, ratio off k_r by {worstSheetRatio:P3}; " +
                $"isolated radius off by {worstIsolated:P4}");

            Assert.That(worstEqual, Is.LessThanOrEqualTo(0.01f), "interior radii not equal");
            Assert.That(worstInterior, Is.LessThanOrEqualTo(0.01f), "interior radius");
            Assert.That(worstShift, Is.LessThanOrEqualTo(1e-3f), "interior centre shift");
            Assert.That(worstFaceAngle, Is.LessThanOrEqualTo(5f), "face short axis");
            Assert.That(smallestFaceRatio, Is.GreaterThanOrEqualTo(2f), "face ratio");
            Assert.That(worstInward, Is.LessThanOrEqualTo(inwardBound), "inward shift with λ = 0.9");
            Assert.That(worstEnd, Is.LessThanOrEqualTo(1e-3f), "face outer end at the physical surface");
            Assert.That(worstSheetAngle, Is.LessThanOrEqualTo(5f), "sheet short axis");
            Assert.That(worstSheetRatio, Is.LessThanOrEqualTo(0.01f), "sheet ratio");
            Assert.That(worstIsolated, Is.LessThanOrEqualTo(1e-3f), "isolated radius");
        }

        // ---------------------------------------------------------------------------------------------------------
        // Splatting, thickness and composite
        // ---------------------------------------------------------------------------------------------------------

        struct Ellipsoid
        {
            public D3 centre, a0, a1, a2;
        }

        static Ellipsoid[] RandomEllipsoids(int count, int seed, bool orthographic)
        {
            var rng = new System.Random(seed);
            double U(double a, double b) => a + (b - a) * rng.NextDouble();
            var result = new Ellipsoid[count];
            for (int i = 0; i < count; i++)
            {
                double z = U(2.5, 6.0);
                double spread = orthographic ? 1.6 : 0.5 * z;
                var q = new Quaternion((float)U(-1, 1), (float)U(-1, 1), (float)U(-1, 1), (float)U(-1, 1)).normalized;
                result[i] = new Ellipsoid
                {
                    centre = new D3(U(-spread, spread) * 1.3, U(-spread, spread), -z),
                    a0 = q * new Vector3((float)U(0.05, 0.3), 0f, 0f),
                    a1 = q * new Vector3(0f, (float)U(0.05, 0.3), 0f),
                    a2 = q * new Vector3(0f, 0f, (float)U(0.05, 0.3)),
                };
            }
            return result;
        }

        static GraphicsBuffer EllipsoidBuffer(SolverCore core, int[] slots, Ellipsoid[] ellipsoids)
        {
            var data = new Vector4[core.ParticleCapacity * FluidAnisotropy.Stride];
            for (int i = 0; i < ellipsoids.Length; i++)
            {
                int s = slots[i];
                data[s * 4] = new Vector4((float)ellipsoids[i].centre.x, (float)ellipsoids[i].centre.y,
                    (float)ellipsoids[i].centre.z, 1f);
                data[s * 4 + 1] = ellipsoids[i].a0.ToVector3();
                data[s * 4 + 2] = ellipsoids[i].a1.ToVector3();
                data[s * 4 + 3] = ellipsoids[i].a2.ToVector3();
            }
            var buffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, data.Length, 16);
            buffer.SetData(data);
            return buffer;
        }

        // Eye depth of a plane through p0 with normal n along the ray of texel (x, y); infinity where it is behind.
        static double PlaneDepth(in FluidSurfaceCamera camera, int width, int height, int x, int y, D3 p0, D3 normal)
        {
            H.Ray(camera, width, height, x, y, out D3 origin, out D3 direction);
            double t = D3.Dot(normal, p0 - origin) / D3.Dot(normal, direction);
            return t > 0.0 ? t : double.PositiveInfinity;
        }

        static double NearestEllipsoid(Ellipsoid[] ellipsoids, D3 origin, D3 direction, double near)
        {
            double nearest = double.PositiveInfinity;
            foreach (Ellipsoid e in ellipsoids)
            {
                if (H.IntersectEllipsoid(origin, direction, e.centre, e.a0, e.a1, e.a2, out double t) && t > near)
                    nearest = Math.Min(nearest, t);
            }
            return nearest;
        }

        /// <summary>
        /// Acceptance 3: the depth pass against the analytic nearest ray–ellipsoid intersection at every texel centre,
        /// for 40 random ellipsoids with a perspective and an orthographic camera. Coverage differs in at most 0.05 %
        /// of the texels; the relative depth error is ≤ 1e-4 in 99.9 % of the texels both cover and ≤ 1e-3 in all.
        /// Redesigned after a first run in the scene: a scene plane cuts through some of the ellipsoids, and the depth
        /// pass ignores it (it first had to hide all fluid at or behind the scene; the composite hides it now, at full
        /// resolution, see Composite_LeavesSceneUntouched).
        /// </summary>
        [Test]
        public void Splat_MatchesAnalyticEllipsoids([Values(false, true)] bool orthographic)
        {
            const int w = 320, h = 240, count = 40;
            using var harness = new H(w, h);
            using var core = new SolverCore(StaticSettings(0.05f, 64));
            int[] slots = AddParticles(core, new Vector3[count], 0);
            core.Simulate(0f);
            Ellipsoid[] ellipsoids = RandomEllipsoids(count, orthographic ? 11 : 5, orthographic);
            using GraphicsBuffer buffer = EllipsoidBuffer(core, slots, ellipsoids);
            FluidSurfaceCamera camera = orthographic
                ? H.Orthographic(w, h, 2.2f, Matrix4x4.identity)
                : H.Perspective(w, h, 60f, Matrix4x4.identity);
            var planePoint = new D3(0.0, 0.0, -4.0);
            D3 planeNormal = new D3(0.4, 0.2, 1.0).Normalized;
            harness.SetSceneDepth(camera, (x, y) => PlaneDepth(camera, w, h, x, y, planePoint, planeNormal));
            var settings = new FluidSurfaceSettings();
            List<FluidSurfaceSource> sources = Sources(core, buffer, settings);
            harness.Run(cmd =>
            {
                harness.Pipeline.SetCamera(cmd, camera, harness.Targets);
                harness.Pipeline.RecordSplat(cmd, camera, harness.Targets, sources);
            });
            float[] depth = H.ReadFloats(harness.DepthA);

            int coverageMismatch = 0, both = 0, behindScene = 0;
            var errors = new List<double>();
            for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++)
            {
                H.Ray(camera, w, h, x, y, out D3 origin, out D3 direction);
                double scene = PlaneDepth(camera, w, h, x, y, planePoint, planeNormal);
                double expected = NearestEllipsoid(ellipsoids, origin, direction, camera.near);
                if (!double.IsInfinity(expected) && expected > scene)
                    behindScene++;
                float actual = depth[y * w + x];
                bool covered = actual > 0f;
                if (covered != !double.IsInfinity(expected))
                {
                    coverageMismatch++;
                    continue;
                }
                if (!covered)
                    continue;
                both++;
                errors.Add(Math.Abs(actual - expected) / expected);
            }
            errors.Sort();
            double p999 = errors.Count > 0 ? errors[Math.Min(errors.Count - 1, (int)(0.999 * errors.Count))] : 0.0;
            double max = errors.Count > 0 ? errors[^1] : 0.0;
            float mismatchFraction = (float)coverageMismatch / (w * h);
            TestContext.WriteLine($"{(orthographic ? "orthographic" : "perspective")}: {both} texels covered by both, " +
                $"{coverageMismatch} coverage mismatches ({mismatchFraction:P4}), relative depth error 99.9 % " +
                $"{p999:E2}, max {max:E2}; {behindScene} texels of fluid behind the scene plane");

            Assert.That(both, Is.GreaterThan(w * h / 20), "precondition: the ellipsoids must cover the view");
            Assert.That(behindScene, Is.GreaterThan(0), "precondition: the scene plane must hide some fluid");
            Assert.That(mismatchFraction, Is.LessThanOrEqualTo(0.0005f), "coverage");
            Assert.That(p999, Is.LessThanOrEqualTo(1e-4), "depth error (99.9 %)");
            Assert.That(max, Is.LessThanOrEqualTo(1e-3), "depth error (max)");
        }

        /// <summary>
        /// Acceptance 4: a slab of particles on the rest lattice, 8 layers deep (16r) and 24 × 24 wide, seen head-on.
        /// Its mean thickness over the texels whose ray crosses the slab at least 8 particles from its sides equals 16r
        /// within ±10 %.
        /// </summary>
        [Test]
        public void Thickness_MatchesSlabDepth()
        {
            const float r = 0.05f;
            const float d = 2f * r;
            const int w = 256, h = 256, layers = 8, side = 24;
            using var harness = new H(w, h);
            using var core = new SolverCore(StaticSettings(r, 8192));
            var positions = new List<Vector3>();
            const float front = -4f;
            for (int k = 0; k < layers; k++)
            for (int j = 0; j < side; j++)
            for (int i = 0; i < side; i++)
                positions.Add(new Vector3((i - (side - 1) * 0.5f) * d, (j - (side - 1) * 0.5f) * d, front - r - k * d));
            AddParticles(core, positions, FluidPhase);
            core.Simulate(0f);
            FluidSurfaceCamera camera = H.Perspective(w, h, 60f, Matrix4x4.identity);
            harness.SetSceneDepth(camera);
            List<FluidSurfaceSource> sources = Sources(core, null, new FluidSurfaceSettings());
            harness.Run(cmd =>
            {
                harness.Pipeline.SetCamera(cmd, camera, harness.Targets);
                harness.Pipeline.RecordSplat(cmd, camera, harness.Targets, sources);
            });
            Vector4[] optical = H.ReadHalf4(harness.Optical);

            const float slab = layers * d;
            const float inner = (side * 0.5f - 8f) * d;
            double sum = 0.0;
            int texels = 0;
            for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++)
            {
                H.Ray(camera, w, h, x, y, out D3 origin, out D3 direction);
                D3 atFront = origin + direction * -front;
                D3 atBack = origin + direction * (slab - front);
                if (Math.Abs(atFront.x) > inner || Math.Abs(atFront.y) > inner || Math.Abs(atBack.x) > inner ||
                    Math.Abs(atBack.y) > inner)
                    continue;
                sum += optical[y * w + x].w;
                texels++;
            }
            double mean = sum / texels;
            TestContext.WriteLine($"{texels} texels: mean thickness {mean:F4} m against {slab:F4} m " +
                $"({mean / slab - 1.0:P2})");
            Assert.That(texels, Is.GreaterThan(1000), "precondition: central region");
            Assert.That(Math.Abs(mean / slab - 1.0), Is.LessThanOrEqualTo(0.1), "mean thickness");
        }

        /// <summary>
        /// Acceptance 8: the composite leaves texels without fluid, and texels where the scene lies in front of the
        /// fluid, bit for bit as they were; covered texels are finite.
        /// </summary>
        [Test]
        public void Composite_LeavesSceneUntouched()
        {
            const int w = 256, h = 192, count = 30;
            using var harness = new H(w, h);
            using var core = new SolverCore(StaticSettings(0.05f, 64));
            int[] slots = AddParticles(core, new Vector3[count], 0);
            core.Simulate(0f);
            Ellipsoid[] ellipsoids = RandomEllipsoids(count, 3, false);
            using GraphicsBuffer buffer = EllipsoidBuffer(core, slots, ellipsoids);
            FluidSurfaceCamera camera = H.Perspective(w, h, 60f, Matrix4x4.identity);
            camera.lightDirection = new Vector3(0.3f, 0.8f, 0.5f).normalized;
            camera.lightColor = UnityEngine.Color.white;
            camera.ambientSky = new UnityEngine.Color(0.4f, 0.45f, 0.5f);
            camera.ambientGround = new UnityEngine.Color(0.2f, 0.18f, 0.15f);
            // An occluder 2 m away over the left 40 % of the view, in front of every ellipsoid.
            harness.SetSceneDepth(camera, (x, y) => x < 0.4 * w ? 2.0 : double.PositiveInfinity);

            // A pattern in the camera target.
            var pattern = new Texture2D(w, h, UnityEngine.Experimental.Rendering.GraphicsFormat.R16G16B16A16_SFloat,
                UnityEngine.Experimental.Rendering.TextureCreationFlags.None);
            var pixels = new ushort[w * h * 4];
            for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++)
            {
                int i = 4 * (y * w + x);
                pixels[i] = Mathf.FloatToHalf((x % 17) / 16f);
                pixels[i + 1] = Mathf.FloatToHalf((y % 13) / 12f);
                pixels[i + 2] = Mathf.FloatToHalf(((x + y) % 7) / 6f);
                pixels[i + 3] = Mathf.FloatToHalf(1f);
            }
            pattern.SetPixelData(pixels, 0);
            pattern.Apply(false, false);
            Graphics.CopyTexture(pattern, harness.Color);
            UnityEngine.Object.DestroyImmediate(pattern);

            List<FluidSurfaceSource> sources = Sources(core, buffer, new FluidSurfaceSettings());
            float[] splat = null;
            harness.Run(cmd =>
            {
                cmd.SetRenderTarget(harness.Color, harness.CameraDepth);
                cmd.ClearRenderTarget(true, false, UnityEngine.Color.clear);
                harness.Pipeline.SetCamera(cmd, camera, harness.Targets);
                harness.Pipeline.RecordSplat(cmd, camera, harness.Targets, sources);
            });
            splat = H.ReadFloats(harness.DepthA);
            harness.Run(cmd =>
            {
                RenderTargetIdentifier depth = harness.Pipeline.RecordSmoothing(cmd, harness.Targets, sources);
                harness.Pipeline.RecordComposite(cmd, harness.Targets, depth, copyBackground: true);
            });
            ushort[] result = H.ReadRawHalf4(harness.Color);

            int untouchedChecked = 0, changedWithoutFluid = 0, occluded = 0, changedOccluded = 0, covered = 0;
            int notFinite = 0;
            for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++)
            {
                int i = y * w + x;
                bool same = result[4 * i] == pixels[4 * i] && result[4 * i + 1] == pixels[4 * i + 1] &&
                    result[4 * i + 2] == pixels[4 * i + 2] && result[4 * i + 3] == pixels[4 * i + 3];
                H.Ray(camera, w, h, x, y, out D3 origin, out D3 direction);
                bool fluidBehindOccluder = x < 0.4 * w &&
                    !double.IsInfinity(NearestEllipsoid(ellipsoids, origin, direction, camera.near));
                if (fluidBehindOccluder)
                {
                    occluded++;
                    if (!same)
                        changedOccluded++;
                }
                if (splat[i] <= 0f)
                {
                    untouchedChecked++;
                    if (!same)
                        changedWithoutFluid++;
                }
                else
                {
                    covered++;
                    for (int c = 0; c < 4; c++)
                    {
                        if (!float.IsFinite(Mathf.HalfToFloat(result[4 * i + c])))
                            notFinite++;
                    }
                }
            }
            TestContext.WriteLine($"{untouchedChecked} texels without fluid ({changedWithoutFluid} changed), " +
                $"{occluded} with fluid behind the occluder ({changedOccluded} changed), {covered} covered " +
                $"({notFinite} non-finite channels)");
            Assert.That(covered, Is.GreaterThan(w * h / 20), "precondition: fluid in view");
            Assert.That(occluded, Is.GreaterThan(0), "precondition: fluid behind the occluder");
            Assert.That(changedWithoutFluid, Is.Zero, "texels without fluid changed");
            Assert.That(changedOccluded, Is.Zero, "texels behind the occluder changed");
            Assert.That(notFinite, Is.Zero, "non-finite colour");
        }

        // ---------------------------------------------------------------------------------------------------------
        // Curvature flow
        // ---------------------------------------------------------------------------------------------------------

        static FluidSurfaceSettings FlowSettings(int iterations, float smoothingLength = 1000f,
            float threshold = 4f) => new()
        {
            smoothingIterations = iterations,
            smoothingLength = smoothingLength,
            discontinuityThreshold = threshold,
        };

        static float[] RunFlow(H harness, in FluidSurfaceCamera camera, SolverCore core, float[] depth, byte[] index,
            params FluidSurfaceSettings[] settings)
        {
            harness.SetSceneDepth(camera);
            harness.UploadDepth(depth, index);
            var sources = new List<FluidSurfaceSource>();
            foreach (FluidSurfaceSettings s in settings)
                sources.Add(new FluidSurfaceSource { core = core, settings = s, solverToWorld = Matrix4x4.identity });
            RenderTargetIdentifier result = default;
            FluidSurfaceCamera c = camera;
            harness.Run(cmd =>
            {
                harness.Pipeline.SetCamera(cmd, c, harness.Targets);
                result = harness.Pipeline.RecordSmoothing(cmd, harness.Targets, sources);
            });
            return H.ReadFloats(harness.Texture(result));
        }

        /// <summary>
        /// Acceptance 5, planes: a plane tilted 60° against the view fills the buffer; after 100 iterations at the
        /// largest stable step every texel, also at the screen edge, keeps its depth within 1e-4 relative. The
        /// discontinuity threshold is raised so the far, steep part of the plane counts as one surface.
        /// </summary>
        [Test]
        public void CurvatureFlow_KeepsPlanes()
        {
            const int w = 256, h = 192;
            using var harness = new H(w, h);
            using var core = new SolverCore(StaticSettings(0.05f, 16));
            FluidSurfaceCamera camera = H.Perspective(w, h, 40f, Matrix4x4.identity);
            double angle = 60.0 * Math.PI / 180.0;
            var normal = new D3(Math.Sin(angle), 0.0, Math.Cos(angle));
            var point = new D3(0.0, 0.0, -3.0);
            var depth = new float[w * h];
            for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++)
                depth[y * w + x] = (float)PlaneDepth(camera, w, h, x, y, point, normal);
            Assert.That(depth.All(z => z > 0f && float.IsFinite(z)), "precondition: the plane fills the buffer");

            float[] result = RunFlow(harness, camera, core, depth, new byte[w * h], FlowSettings(100, threshold: 1e6f));
            double worst = 0.0;
            for (int i = 0; i < depth.Length; i++)
                worst = Math.Max(worst, Math.Abs(result[i] - depth[i]) / depth[i]);
            TestContext.WriteLine($"depths {depth.Min():F3}–{depth.Max():F3} m; worst relative change after 100 " +
                $"iterations {worst:E2}");
            Assert.That(worst, Is.LessThanOrEqualTo(1e-4), "plane not kept");
        }

        /// <summary>
        /// Acceptance 5, sphere: one iteration on the depth of a sphere of radius 0.3 m, 1.2 m away, gives
        /// H = Δz / Δt; over the inner 70 % of its disc the mean equals 1/R within 2 % and 95 % of the texels are within
        /// 10 %.
        /// </summary>
        [Test]
        public void CurvatureFlow_MeasuresSphereCurvature()
        {
            const int w = 256, h = 256;
            const double radius = 0.3;
            using var harness = new H(w, h);
            using var core = new SolverCore(StaticSettings(0.05f, 16));
            FluidSurfaceCamera camera = H.Perspective(w, h, 60f, Matrix4x4.identity);
            var centre = new D3(0.0, 0.0, -1.2);
            var depth = new float[w * h];
            var index = new byte[w * h];
            var inner = new bool[w * h];
            for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++)
            {
                H.Ray(camera, w, h, x, y, out D3 origin, out D3 direction);
                if (H.IntersectEllipsoid(origin, direction, centre, new D3(radius, 0, 0), new D3(0, radius, 0),
                    new D3(0, 0, radius), out double t))
                {
                    depth[y * w + x] = (float)t;
                    D3 unit = direction.Normalized;
                    D3 closest = origin + unit * D3.Dot(centre - origin, unit);
                    inner[y * w + x] = (closest - centre).Length <= 0.7 * radius;
                }
            }

            float[] result = RunFlow(harness, camera, core, depth, index, FlowSettings(1));
            Matrix4x4 p = camera.projection;
            double texelPerDepth = Math.Min(2.0 / (w * p.m00), 2.0 / (h * p.m11));
            var curvatures = new List<double>();
            for (int i = 0; i < depth.Length; i++)
            {
                if (!inner[i])
                    continue;
                double texel = texelPerDepth * depth[i];
                double dt = 0.4 * texel * texel;
                curvatures.Add((result[i] - depth[i]) / dt);
            }
            double expected = 1.0 / radius;
            double mean = curvatures.Average();
            double within = curvatures.Count(c => Math.Abs(c / expected - 1.0) <= 0.1) / (double)curvatures.Count;
            TestContext.WriteLine($"{curvatures.Count} texels: mean H {mean:F4} 1/m against {expected:F4} " +
                $"({mean / expected - 1.0:P2}); {within:P1} within 10 %");
            Assert.That(curvatures.Count, Is.GreaterThan(2000), "precondition: inner disc");
            Assert.That(Math.Abs(mean / expected - 1.0), Is.LessThanOrEqualTo(0.02), "mean curvature");
            Assert.That(within, Is.GreaterThanOrEqualTo(0.95), "texels within 10 %");
        }

        // Mean curvature at texel (x, y) of a depth buffer from its 3x3 neighbours, as FluidSmoothing.compute
        // computes it away from boundaries, in double precision.
        static double MeanCurvature(FluidSurfaceCamera camera, int w, int h, float[] depth, int x, int y)
        {
            D3 P(int px, int py)
            {
                H.Ray(camera, w, h, px, py, out D3 origin, out D3 direction);
                return origin + direction * depth[py * w + px];
            }
            D3 c = P(x, y);
            D3 r = P(x + 1, y), l = P(x - 1, y), u = P(x, y + 1), d = P(x, y - 1);
            D3 ru = P(x + 1, y + 1), rd = P(x + 1, y - 1), lu = P(x - 1, y + 1), ld = P(x - 1, y - 1);
            D3 px1 = 0.5 * (r - l), py1 = 0.5 * (u - d);
            D3 pxx = r - 2.0 * c + l, pyy = u - 2.0 * c + d, pxy = 0.25 * (ru - rd - lu + ld);
            D3 n = D3.Cross(px1, py1).Normalized;
            if (D3.Dot(n, -c) < 0.0)
                n = -n;
            double e = D3.Dot(px1, px1), f = D3.Dot(px1, py1), g = D3.Dot(py1, py1);
            return (e * D3.Dot(pyy, n) - 2.0 * f * D3.Dot(pxy, n) + g * D3.Dot(pxx, n)) / (2.0 * (e * g - f * f));
        }

        /// <summary>
        /// Acceptance 5, bumps and silhouettes: a layer of spheres (radius 1.25r on the 2r lattice) seen at 45°, in
        /// front of a plane of another renderer that touches it in depth (0.5r behind the sphere centres), 40
        /// iterations. The mean |H| of the layer (texels four texels inside its silhouette), measured every 5
        /// iterations, decreases every time and ends at ≤ ¼ of its start; the layer's mean depth moves by ≤ 0.1r; the
        /// plane keeps its depth within 1e-4 relative.
        /// </summary>
        [Test]
        public void CurvatureFlow_SmoothsBumpsWithoutMixing()
        {
            const int w = 320, h = 240;
            const float r = 0.025f;
            const int half = 12;
            using var harness = new H(w, h);
            using var core = new SolverCore(StaticSettings(r, 16));
            FluidSurfaceCamera camera = H.Perspective(w, h, 60f, Matrix4x4.identity);
            double tilt = 45.0 * Math.PI / 180.0;
            var centre = new D3(0.0, 0.0, -2.5);
            var normal = new D3(0.0, Math.Sin(tilt), Math.Cos(tilt));
            var u = new D3(1.0, 0.0, 0.0);
            D3 v = D3.Cross(normal, u);
            var spheres = new List<D3>();
            for (int j = -half; j < half; j++)
            for (int i = -half; i < half; i++)
                spheres.Add(centre + u * ((i + 0.5) * 2 * r) + v * ((j + 0.5) * 2 * r));
            double sphereRadius = 1.25 * r;
            D3 planePoint = centre - normal * (0.5 * r);

            var depth = new float[w * h];
            var index = new byte[w * h];
            var layer = new bool[w * h];
            for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++)
            {
                H.Ray(camera, w, h, x, y, out D3 origin, out D3 direction);
                double nearest = double.PositiveInfinity;
                var ax = new D3(sphereRadius, 0, 0);
                var ay = new D3(0, sphereRadius, 0);
                var az = new D3(0, 0, sphereRadius);
                foreach (D3 s in spheres)
                {
                    if (H.IntersectEllipsoid(origin, direction, s, ax, ay, az, out double t) && t > 0.0)
                        nearest = Math.Min(nearest, t);
                }
                int k = y * w + x;
                if (!double.IsInfinity(nearest))
                {
                    depth[k] = (float)nearest;
                    layer[k] = true;
                }
                else
                {
                    depth[k] = (float)PlaneDepth(camera, w, h, x, y, planePoint, normal);
                    index[k] = 1;
                }
            }
            var measured = new bool[w * h];
            for (int y = 4; y < h - 4; y++)
            for (int x = 4; x < w - 4; x++)
            {
                bool inside = true;
                for (int dy = -4; dy <= 4 && inside; dy++)
                for (int dx = -4; dx <= 4 && inside; dx++)
                    inside = layer[(y + dy) * w + x + dx];
                measured[y * w + x] = inside;
            }
            double MeanAbsH(float[] z)
            {
                double sum = 0.0;
                int count = 0;
                for (int y = 1; y < h - 1; y++)
                for (int x = 1; x < w - 1; x++)
                {
                    if (!measured[y * w + x])
                        continue;
                    sum += Math.Abs(MeanCurvature(camera, w, h, z, x, y));
                    count++;
                }
                return sum / count;
            }
            double MeanLayerDepth(float[] z)
            {
                double sum = 0.0;
                int count = 0;
                for (int i = 0; i < z.Length; i++)
                {
                    if (layer[i])
                    {
                        sum += z[i];
                        count++;
                    }
                }
                return sum / count;
            }
            Assert.That(measured.Count(m => m), Is.GreaterThan(5000), "precondition: measured region");

            var settings = new FluidSurfaceSettings { smoothingIterations = 5 };
            var planeSettings = new FluidSurfaceSettings { smoothingIterations = 5 };
            float[] current = depth;
            var history = new List<double> { MeanAbsH(depth) };
            for (int block = 0; block < 8; block++)
            {
                current = RunFlow(harness, camera, core, current, index, settings, planeSettings);
                history.Add(MeanAbsH(current));
            }
            bool decreasing = true;
            for (int i = 1; i < history.Count; i++)
                decreasing &= history[i] < history[i - 1];
            double drift = Math.Abs(MeanLayerDepth(current) - MeanLayerDepth(depth));
            double planeWorst = 0.0;
            for (int i = 0; i < depth.Length; i++)
            {
                if (!layer[i])
                    planeWorst = Math.Max(planeWorst, Math.Abs(current[i] - depth[i]) / depth[i]);
            }
            TestContext.WriteLine("mean |H| every 5 iterations: " +
                string.Join(", ", history.Select(x => x.ToString("F2"))) + " 1/m");
            TestContext.WriteLine($"ratio {history[^1] / history[0]:F4}; mean depth drift {drift / r:F4} r; plane " +
                $"worst relative change {planeWorst:E2}");
            Assert.That(decreasing, Is.True, "mean |H| did not decrease every time");
            Assert.That(history[^1], Is.LessThanOrEqualTo(0.25 * history[0]), "mean |H| at the end");
            Assert.That(drift, Is.LessThanOrEqualTo(0.1 * r), "mean depth drift");
            Assert.That(planeWorst, Is.LessThanOrEqualTo(1e-4), "plane mixed with the layer");
        }

        // ---------------------------------------------------------------------------------------------------------
        // Simulated fluid
        // ---------------------------------------------------------------------------------------------------------

        sealed class RenderedView
        {
            public float[] depth;
            public Vector4[] normals;
            public FluidSurfaceCamera camera;
            public int width, height;

            public bool Covered(int x, int y) => depth[y * width + x] > 0f;

            public Vector3 WorldPosition(int x, int y)
            {
                H.Ray(camera, width, height, x, y, out D3 origin, out D3 direction);
                D3 view = origin + direction * depth[y * width + x];
                return camera.view.inverse.MultiplyPoint3x4(view.ToVector3());
            }

            public Vector3 WorldNormal(int x, int y) =>
                camera.view.inverse.MultiplyVector(normals[y * width + x]).normalized;
        }

        static RenderedView Render(SolverCore core, FluidSurfaceSettings settings, FluidSurfaceCamera camera,
            int bufferWidth, int bufferHeight)
        {
            using var harness = new H(bufferWidth, bufferHeight, camera.width, camera.height);
            harness.SetSceneDepth(camera);
            ComputeEllipsoids(core, settings, out FluidAnisotropy anisotropy);
            try
            {
                List<FluidSurfaceSource> sources = Sources(core, anisotropy.Ellipsoids, settings);
                RenderTargetIdentifier result = default;
                harness.Run(cmd =>
                {
                    harness.Pipeline.SetCamera(cmd, camera, harness.Targets);
                    harness.Pipeline.RecordSplat(cmd, camera, harness.Targets, sources);
                    result = harness.Pipeline.RecordSmoothing(cmd, harness.Targets, sources);
                });
                return new RenderedView
                {
                    depth = H.ReadFloats(harness.Texture(result)),
                    normals = H.ReadHalf4(harness.Normals),
                    camera = camera,
                    width = bufferWidth,
                    height = bufferHeight,
                };
            }
            finally
            {
                anisotropy.Dispose();
            }
        }

        /// <summary>
        /// Acceptance 6: water at rest in a box of 1.2 m × 0.8 m, 0.3 m deep (r = 2.5 cm, the tank configuration of
        /// scene 06), settled for 10 s, rendered with the default settings from 45° above (960 × 540, buffers at half
        /// resolution). Over the pool's interior (3r from the walls): the median height of the rendered surface lies
        /// within ±0.5r of the physical surface (mean top particle centre + r; a top particle has no particle above it
        /// within 1.5r horizontally); the normals deviate from vertical by
        /// at most 5° RMS; no NaN. Seen from above (orthographic, texel r/4), the rendered fluid reaches within
        /// 0.5r + one texel of every wall. The plain-sphere rendering is reported as the baseline.
        /// </summary>
        [Test]
        public void RestingPool_RendersAtThePhysicalSurface()
        {
            const float r = 0.025f;
            const float halfX = 0.6f, halfZ = 0.4f, depthOfWater = 0.3f;
            SolverSettings solverSettings = PbfSettings(4096, r);
            solverSettings.surfaceTension = 0.05f;
            using var core = new SolverCore(solverSettings);
            core.SetColliders(Walls(halfX, halfZ, 0.6f));
            using var fluid = new FluidInstance(core, FluidSettings.Default);
            Assert.That(fluid.Add(FluidShapes.Box(new Vector3(0f, 0.5f * depthOfWater, 0f), Quaternion.identity,
                new Vector3(2f * halfX, depthOfWater, 2f * halfZ), r), Vector3.zero), Is.True);
            // 10 s: the lattice the water starts on rearranges slowly; after 3 s the fastest particle still moved at
            // 0.11 m/s (mean 0.03 m/s), after 10 s at 0.03 m/s.
            for (int step = 0; step < 2400; step++)
                core.Step();

            // Physical surface: the mean centre of the top particles in the interior, plus r. A top particle has no
            // other particle above it within 1.5r horizontally (the particles settle in layers; a particle of the
            // second layer lies under a gap of the top layer, at most √2 r from its neighbours there).
            var particles = new ParticleState[core.ParticleCapacity];
            core.ReadParticles(particles);
            var positions = new List<Vector3>();
            var speeds = new List<float>();
            foreach (int slot in fluid.Slots)
            {
                positions.Add(particles[slot].position);
                speeds.Add(particles[slot].velocity.magnitude);
            }
            var tops = new List<float>();
            foreach (Vector3 p in positions)
            {
                if (Mathf.Abs(p.x) > halfX - 3f * r || Mathf.Abs(p.z) > halfZ - 3f * r)
                    continue;
                bool covered = false;
                foreach (Vector3 q in positions)
                {
                    if (q.y > p.y + 0.1f * r && new Vector2(q.x - p.x, q.z - p.z).magnitude < 1.5f * r)
                    {
                        covered = true;
                        break;
                    }
                }
                if (!covered)
                    tops.Add(p.y);
            }
            float surface = tops.Average() + r;
            float volumeLevel = positions.Count * Mathf.Pow(2f * r, 3f) / (4f * halfX * halfZ);
            // At rest: single surface particles keep jittering at up to about 0.1 m/s, so the precondition takes the
            // 99th percentile of the speeds.
            speeds.Sort();
            float speed = speeds[(int)(0.99f * speeds.Count)];
            TestContext.WriteLine($"{fluid.Count} particles at rest (99 % below {speed:F3} m/s, fastest " +
                $"{speeds[^1]:F3} m/s); physical surface {surface:F4} m from {tops.Count} top particles (top " +
                $"particles {tops.Min():F4}–{tops.Max():F4} m; the volume at rest density would fill to " +
                $"{volumeLevel:F4} m)");

            var target = new Vector3(0f, surface, 0f);
            FluidSurfaceCamera angled = H.Perspective(960, 540, 60f,
                H.LookAt(target + new Vector3(0f, 1.1f, -1.1f), target, Vector3.up));
            (float median, float rms, int texels, int nan) Measure(FluidSurfaceSettings settings)
            {
                RenderedView view = Render(core, settings, angled, 480, 270);
                var heights = new List<float>();
                double squares = 0.0;
                int nan = 0;
                for (int y = 0; y < view.height; y++)
                for (int x = 0; x < view.width; x++)
                {
                    if (!view.Covered(x, y))
                        continue;
                    Vector3 p = view.WorldPosition(x, y);
                    Vector3 n = view.WorldNormal(x, y);
                    if (!IsFinite(p) || !IsFinite(n))
                    {
                        nan++;
                        continue;
                    }
                    if (Mathf.Abs(p.x) > halfX - 3f * r || Mathf.Abs(p.z) > halfZ - 3f * r)
                        continue;
                    heights.Add(p.y);
                    float angle = Vector3.Angle(n, Vector3.up);
                    squares += angle * angle;
                }
                heights.Sort();
                return (heights[heights.Count / 2], (float)Math.Sqrt(squares / heights.Count), heights.Count, nan);
            }

            (float median, float rms, int texels, int nan) = Measure(new FluidSurfaceSettings());
            var spheres = new FluidSurfaceSettings { maxAnisotropy = 1f, isolatedNeighbors = 0 };
            (float sphereMedian, float sphereRms, _, _) = Measure(spheres);
            TestContext.WriteLine($"default: {texels} texels over the interior, median height " +
                $"{(median - surface) / r:+0.000;-0.000} r from the physical surface, normals {rms:F2}° RMS, {nan} NaN");
            TestContext.WriteLine($"plain spheres (baseline): median {(sphereMedian - surface) / r:+0.000;-0.000} r, " +
                $"normals {sphereRms:F2}° RMS");

            // Seen from above.
            const float texel = 0.25f * r;
            int width = Mathf.RoundToInt(1.4f / texel), height = Mathf.RoundToInt(1.0f / texel);
            FluidSurfaceCamera above = H.Orthographic(width, height, 0.5f,
                H.LookAt(new Vector3(0f, 2f, 0f), Vector3.zero, Vector3.forward));
            RenderedView top = Render(core, new FluidSurfaceSettings(), above, width, height);
            float worstGap = 0f;
            string gaps = "";
            foreach ((Vector3 inward, float wall) in new[] { (Vector3.left, halfX), (Vector3.right, halfX),
                (Vector3.back, halfZ), (Vector3.forward, halfZ) })
            {
                float wallGap = 0f;
                bool alongX = inward.x != 0f;
                float extent = alongX ? halfZ : halfX;
                for (float s = -0.5f * extent; s <= 0.5f * extent; s += texel)
                {
                    // Walk from the wall inwards until a covered texel.
                    for (float depthIn = 0f; depthIn < 0.25f; depthIn += 0.25f * texel)
                    {
                        Vector3 p = alongX
                            ? new Vector3(-inward.x * wall + inward.x * depthIn, 0f, s)
                            : new Vector3(s, 0f, -inward.z * wall + inward.z * depthIn);
                        Vector3 v = above.view.MultiplyPoint3x4(p);
                        Matrix4x4 proj = above.projection;
                        float u = 0.5f * (proj.m00 * v.x + proj.m03 + 1f);
                        float w = 0.5f * (proj.m11 * v.y + proj.m13 + 1f);
                        int tx = Mathf.FloorToInt(u * width), ty = Mathf.FloorToInt(w * height);
                        if (tx < 0 || ty < 0 || tx >= width || ty >= height || !top.Covered(tx, ty))
                            continue;
                        wallGap = Mathf.Max(wallGap, depthIn);
                        break;
                    }
                }
                worstGap = Mathf.Max(worstGap, wallGap);
                gaps += $" {wallGap / r:F3} r";
            }
            TestContext.WriteLine($"gap to the walls (−x, +x, −z, +z sides):{gaps}; bound {(0.5f * r + texel) / r:F3} r");

            Assert.That(speed, Is.LessThan(0.05f), "precondition: the water must be at rest");
            Assert.That(texels, Is.GreaterThan(10000), "precondition: interior texels");
            Assert.That(nan, Is.Zero, "NaN");
            Assert.That(Mathf.Abs(median - surface), Is.LessThanOrEqualTo(0.5f * r), "median surface height");
            Assert.That(rms, Is.LessThanOrEqualTo(5f), "normals RMS");
            Assert.That(worstGap, Is.LessThanOrEqualTo(0.5f * r + texel), "gap to the walls");
        }

        /// <summary>
        /// Acceptance 7: a column of 2 × 2 particles, 40 layers tall, seen from the side. Every texel row between its
        /// ends (three particle radii from them) is covered; the mean width is 0.75–1.25 times the physical width 4r.
        /// </summary>
        [Test]
        public void Column_RendersContinuousAtItsWidth()
        {
            const float r = 0.025f;
            const int layers = 40;
            using var core = new SolverCore(StaticSettings(r, 1024));
            var positions = new List<Vector3>();
            for (int k = 0; k < layers; k++)
            {
                float y = r + k * 2f * r;
                positions.Add(new Vector3(-r, y, -r));
                positions.Add(new Vector3(r, y, -r));
                positions.Add(new Vector3(-r, y, r));
                positions.Add(new Vector3(r, y, r));
            }
            AddParticles(core, positions, FluidPhase);
            core.Step();

            float height = layers * 2f * r;
            const float distance = 4.5f;
            var target = new Vector3(0f, 0.5f * height, 0f);
            FluidSurfaceCamera camera = H.Perspective(256, 512, 30f,
                H.LookAt(target + new Vector3(0f, 0f, -distance), target, Vector3.up));
            RenderedView view = Render(core, new FluidSurfaceSettings(), camera, 256, 512);

            Matrix4x4 p = camera.projection;
            float texelWidth = 2f * distance / (p.m00 * view.width);
            int rows = 0, gaps = 0;
            double widthSum = 0.0;
            for (int y = 0; y < view.height; y++)
            {
                // World height of the row at the column's axis.
                H.Ray(camera, view.width, view.height, view.width / 2, y, out D3 origin, out D3 direction);
                float rowHeight = camera.view.inverse.MultiplyPoint3x4((origin + direction * distance).ToVector3()).y;
                if (rowHeight < 3f * r || rowHeight > height - 3f * r)
                    continue;
                int covered = 0;
                for (int x = 0; x < view.width; x++)
                {
                    if (view.Covered(x, y))
                        covered++;
                }
                rows++;
                if (covered == 0)
                    gaps++;
                widthSum += covered * texelWidth;
            }
            double meanWidth = widthSum / rows;
            TestContext.WriteLine($"{rows} rows, {gaps} without fluid; mean width {meanWidth / r:F3} r " +
                $"({meanWidth / (4f * r):F3} of 4r)");
            Assert.That(rows, Is.GreaterThan(300), "precondition: rows");
            Assert.That(gaps, Is.Zero, "rows without fluid");
            Assert.That(meanWidth / (4f * r), Is.InRange(0.75, 1.25), "mean width");
        }

        // ---------------------------------------------------------------------------------------------------------

        static double Component(D3 v, int i) => i == 0 ? v.x : i == 1 ? v.y : v.z;

        static void AddOuter(double[,] m, D3 v, double weight)
        {
            for (int a = 0; a < 3; a++)
            for (int b = 0; b < 3; b++)
                m[a, b] += weight * Component(v, a) * Component(v, b);
        }

        static double Frobenius(double[,] a, double[,] b, out double normB)
        {
            double diff = 0.0, norm = 0.0;
            for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
            {
                diff += (a[i, j] - b[i, j]) * (a[i, j] - b[i, j]);
                norm += b[i, j] * b[i, j];
            }
            normB = Math.Sqrt(norm);
            return Math.Sqrt(diff);
        }

        /// <summary>Eigenvalues (descending) and unit eigenvectors of a symmetric 3x3 matrix by cyclic Jacobi
        /// rotations to convergence (Numerical Recipes §11.1), in double precision.</summary>
        static void SymmetricEigen(double[,] matrix, out double[] values, out D3[] vectors)
        {
            var a = (double[,])matrix.Clone();
            var v = new double[,] { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
            for (int sweep = 0; sweep < 64; sweep++)
            {
                double off = a[0, 1] * a[0, 1] + a[0, 2] * a[0, 2] + a[1, 2] * a[1, 2];
                double diag = a[0, 0] * a[0, 0] + a[1, 1] * a[1, 1] + a[2, 2] * a[2, 2];
                if (off <= 1e-32 * diag)
                    break;
                foreach ((int p, int q) in new[] { (0, 1), (0, 2), (1, 2) })
                {
                    if (Math.Abs(a[p, q]) < 1e-300)
                        continue;
                    double theta = (a[q, q] - a[p, p]) / (2.0 * a[p, q]);
                    double t = Math.Sign(theta == 0.0 ? 1.0 : theta) / (Math.Abs(theta) + Math.Sqrt(theta * theta + 1.0));
                    double c = 1.0 / Math.Sqrt(t * t + 1.0);
                    double s = t * c;
                    for (int k = 0; k < 3; k++)
                    {
                        double akp = a[k, p], akq = a[k, q];
                        a[k, p] = c * akp - s * akq;
                        a[k, q] = s * akp + c * akq;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        double apk = a[p, k], aqk = a[q, k];
                        a[p, k] = c * apk - s * aqk;
                        a[q, k] = s * apk + c * aqk;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        double vkp = v[k, p], vkq = v[k, q];
                        v[k, p] = c * vkp - s * vkq;
                        v[k, q] = s * vkp + c * vkq;
                    }
                }
            }
            var order = new[] { 0, 1, 2 }.OrderByDescending(i => a[i, i]).ToArray();
            values = order.Select(i => a[i, i]).ToArray();
            vectors = order.Select(i => new D3(v[0, i], v[1, i], v[2, i])).ToArray();
        }
    }
}
