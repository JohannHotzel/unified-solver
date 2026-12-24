using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver.Rendering
{
    /// <summary>One renderer's smoke: its solver and settings.</summary>
    struct SmokeRenderSource
    {
        public SolverCore core;
        public Matrix4x4 solverToWorld;
        public SmokeSettings settings;
    }

    /// <summary>
    /// Smoke as Flex §7.2.4 draws it: the diffuse particles sorted back to front and drawn as sprites that grow and
    /// fade with age, lit by the main light through a shadow map into which the particles are rendered as opaque
    /// points, with the light-space depth behind the first smoke as input to an exponential extinction
    /// (Smoke.compute, SmokeSprites.shader). The sprites go into a buffer of half floats, at the camera's resolution
    /// or below, which is then laid over the camera target. Records into a command buffer, so the render graph pass
    /// and the tests share it. Every renderer has its own buffers, sized for its pool of diffuse particles.
    /// </summary>
    sealed class SmokePipeline : IDisposable
    {
        public const int MaxRenderers = 8;

        // Passes of SmokeSprites.shader.
        const int SceneDepthPass = 0;
        const int SpritePass = 1;
        const int CompositePass = 2;

        /// <summary>Pairs sorted in shared memory by one group, SORT_BLOCK in Smoke.compute.</summary>
        public const int SortBlock = 512;

        /// <summary>Key of entries that are not drawn: dead, or not in front of the camera.</summary>
        public const uint HiddenKey = 0xffffffffu;

        static class Ids
        {
            public static readonly int DiffuseParticles = Shader.PropertyToID("_DiffuseParticles");
            public static readonly int DiffuseCapacity = Shader.PropertyToID("_DiffuseCapacity");
            public static readonly int SortCount = Shader.PropertyToID("_SortCount");
            public static readonly int SolverToWorld = Shader.PropertyToID("_SolverToWorld");
            public static readonly int WorldToView = Shader.PropertyToID("_WorldToView");
            public static readonly int MinEyeDepth = Shader.PropertyToID("_MinEyeDepth");
            public static readonly int LightRight = Shader.PropertyToID("_LightRight");
            public static readonly int LightUp = Shader.PropertyToID("_LightUp");
            public static readonly int LightForward = Shader.PropertyToID("_LightForward");
            public static readonly int SortPairs = Shader.PropertyToID("_SortPairs");
            public static readonly int LightBounds = Shader.PropertyToID("_LightBounds");
            public static readonly int ShadowSize = Shader.PropertyToID("_ShadowSize");
            public static readonly int ShadowRadius = Shader.PropertyToID("_ShadowRadius");
            public static readonly int ShadowMap = Shader.PropertyToID("_ShadowMap");
            public static readonly int ShadowTemp = Shader.PropertyToID("_ShadowTemp");
            public static readonly int SmokeLight = Shader.PropertyToID("_SmokeLight");
            public static readonly int Extinction = Shader.PropertyToID("_Extinction");
            public static readonly int SortK = Shader.PropertyToID("_SortK");
            public static readonly int SortJ = Shader.PropertyToID("_SortJ");

            public static readonly int SmokeProjection = Shader.PropertyToID("_SmokeProjection");
            public static readonly int SmokeSprite = Shader.PropertyToID("_SmokeSprite");
            public static readonly int SmokeColor = Shader.PropertyToID("_SmokeColor");
            public static readonly int SmokeLightColor = Shader.PropertyToID("_SmokeLightColor");
            public static readonly int SmokeAmbient = Shader.PropertyToID("_SmokeAmbient");
            public static readonly int SmokeCamera = Shader.PropertyToID("_SmokeCamera");
            public static readonly int SmokeZBufferParams = Shader.PropertyToID("_SmokeZBufferParams");
            public static readonly int SmokeDepthScale = Shader.PropertyToID("_SmokeDepthScale");
            public static readonly int SmokeSceneDepth = Shader.PropertyToID("_SmokeSceneDepth");
            public static readonly int SmokeEyeDepth = Shader.PropertyToID("_SmokeEyeDepth");
            public static readonly int SmokeAccumulation = Shader.PropertyToID("_SmokeAccumulation");
            public static readonly int SmokeTargetSize = Shader.PropertyToID("_SmokeTargetSize");
        }

        /// <summary>The GPU buffers of one renderer.</summary>
        internal sealed class Buffers : IDisposable
        {
            public GraphicsBuffer sortPairs;     // uint2 per entry: key, index into the ring
            public GraphicsBuffer lightBounds;   // 6 ordered floats: min u, v, w, max u, v, w
            public GraphicsBuffer shadowMap;     // ordered light depth per texel
            public GraphicsBuffer shadowTemp;
            public GraphicsBuffer light;         // transmission per ring entry
            public int sortCount;
            public int capacity;
            public int shadowSize;

            public void Ensure(int capacity, int shadowSize)
            {
                int count = SortCount(capacity);
                if (sortPairs == null || this.capacity != capacity || sortCount != count)
                {
                    sortPairs?.Release();
                    light?.Release();
                    sortPairs = new GraphicsBuffer(GraphicsBuffer.Target.Structured, count, 8)
                        { name = "UnifiedSolver.SmokeSortPairs" };
                    light = new GraphicsBuffer(GraphicsBuffer.Target.Structured, Mathf.Max(capacity, 1), 4)
                        { name = "UnifiedSolver.SmokeLight" };
                    sortCount = count;
                    this.capacity = capacity;
                }
                lightBounds ??= new GraphicsBuffer(GraphicsBuffer.Target.Structured, 6, 4)
                    { name = "UnifiedSolver.SmokeLightBounds" };
                if (shadowMap == null || this.shadowSize != shadowSize)
                {
                    shadowMap?.Release();
                    shadowTemp?.Release();
                    shadowMap = new GraphicsBuffer(GraphicsBuffer.Target.Structured, shadowSize * shadowSize, 4)
                        { name = "UnifiedSolver.SmokeShadowMap" };
                    shadowTemp = new GraphicsBuffer(GraphicsBuffer.Target.Structured, shadowSize * shadowSize, 4)
                        { name = "UnifiedSolver.SmokeShadowTemp" };
                    this.shadowSize = shadowSize;
                }
            }

            public void Dispose()
            {
                sortPairs?.Release();
                lightBounds?.Release();
                shadowMap?.Release();
                shadowTemp?.Release();
                light?.Release();
                sortPairs = lightBounds = shadowMap = shadowTemp = light = null;
            }
        }

        readonly ComputeShader compute;
        readonly Material material;
        readonly int clearBoundsKernel;
        readonly int keysKernel;
        readonly int sortLocalKernel;
        readonly int sortGlobalKernel;
        readonly int sortMergeKernel;
        readonly int shadowClearKernel;
        readonly int shadowSplatKernel;
        readonly int filterXKernel;
        readonly int filterYKernel;
        readonly int shadeKernel;
        readonly Buffers[] buffers = new Buffers[MaxRenderers];
        readonly MaterialPropertyBlock[] properties = new MaterialPropertyBlock[MaxRenderers];
        readonly MaterialPropertyBlock compositeProperties = new();
        readonly MaterialPropertyBlock depthProperties = new();

        public SmokePipeline()
        {
            compute = SolverShaders.LoadCompute(SolverShaders.SmokePath);
            material = new Material(SolverShaders.LoadShader(SolverShaders.SmokeSpritesPath))
            {
                name = "UnifiedSolver.SmokeSprites",
                hideFlags = HideFlags.HideAndDontSave,
            };
            clearBoundsKernel = compute.FindKernel("ClearBounds");
            keysKernel = compute.FindKernel("SmokeKeys");
            sortLocalKernel = compute.FindKernel("SortLocal");
            sortGlobalKernel = compute.FindKernel("SortGlobal");
            sortMergeKernel = compute.FindKernel("SortMerge");
            shadowClearKernel = compute.FindKernel("ShadowClear");
            shadowSplatKernel = compute.FindKernel("ShadowSplat");
            filterXKernel = compute.FindKernel("ShadowFilterX");
            filterYKernel = compute.FindKernel("ShadowFilterY");
            shadeKernel = compute.FindKernel("SmokeShade");
            for (int i = 0; i < MaxRenderers; i++)
            {
                buffers[i] = new Buffers();
                properties[i] = new MaterialPropertyBlock();
            }
        }

        /// <summary>The buffers of renderer <paramref name="index"/>, for tests.</summary>
        internal Buffers BuffersOf(int index) => buffers[index];

        /// <summary>Pairs sorted for <paramref name="capacity"/> particles: a power of two, a block at least.</summary>
        public static int SortCount(int capacity) =>
            Mathf.Max(Mathf.NextPowerOfTwo(Mathf.Max(capacity, 1)), SortBlock);

        /// <summary>
        /// Scale from solver to world units under <paramref name="solverToWorld"/> (uniform scale).
        /// </summary>
        public static float WorldScale(Matrix4x4 solverToWorld) => ((Vector3)solverToWorld.GetColumn(0)).magnitude;

        /// <summary>Radius of a new particle's sprite in world units.</summary>
        public static float SpriteRadius(in SmokeRenderSource source) =>
            source.settings.size * source.core.Settings.particleRadius * WorldScale(source.solverToWorld);

        /// <summary>
        /// Light space of <paramref name="camera"/>'s main light: right, up and forward along its rays. Without a main
        /// light, a light from straight above.
        /// </summary>
        public static void LightBasis(in FluidSurfaceCamera camera, out Vector3 right, out Vector3 up,
            out Vector3 forward)
        {
            Vector3 towards = camera.lightDirection.sqrMagnitude > 1e-12f ? camera.lightDirection.normalized
                : Vector3.up;
            forward = -towards;
            Vector3 other = Mathf.Abs(forward.y) < 0.9f ? Vector3.up : Vector3.right;
            right = Vector3.Cross(other, forward).normalized;
            up = Vector3.Cross(forward, right);
        }

        /// <summary>
        /// Sorts, shades and draws the smoke of every source into <paramref name="accumulation"/>, a buffer of half
        /// floats of <paramref name="bufferWidth"/> × <paramref name="bufferHeight"/> pixels over the camera's view,
        /// then lays it over <paramref name="color"/>. The sprites fade against <paramref name="sceneDepth"/>, a depth
        /// texture of the camera target's size, and vanish behind it.
        /// </summary>
        public void Record(CommandBuffer cmd, in FluidSurfaceCamera camera, RenderTargetIdentifier color,
            RenderTargetIdentifier sceneDepth, RenderTargetIdentifier accumulation, int bufferWidth, int bufferHeight,
            IReadOnlyList<SmokeRenderSource> sources)
        {
            int count = Mathf.Min(sources.Count, MaxRenderers);
            for (int i = 0; i < count; i++)
                RecordLight(cmd, camera, sources[i], i);
            RecordSceneDepth(cmd, camera, sceneDepth, bufferWidth, bufferHeight);
            cmd.SetRenderTarget(accumulation);
            cmd.ClearRenderTarget(false, true, Color.clear);
            for (int i = 0; i < count; i++)
                RecordDraw(cmd, camera, sources[i], i);
            cmd.ReleaseTemporaryRT(Ids.SmokeEyeDepth);

            cmd.SetGlobalTexture(Ids.SmokeAccumulation, accumulation);
            compositeProperties.SetVector(Ids.SmokeTargetSize,
                new Vector4(camera.width, camera.height, 1f / camera.width, 1f / camera.height));
            cmd.SetRenderTarget(color);
            cmd.DrawProcedural(Matrix4x4.identity, material, CompositePass, MeshTopology.Triangles, 3, 1,
                compositeProperties);
        }

        /// <summary>
        /// Sorts the diffuse particles of <paramref name="source"/> back to front for <paramref name="camera"/> and
        /// computes the transmission of the main light to each, into the buffers of renderer <paramref name="index"/>.
        /// </summary>
        public void RecordLight(CommandBuffer cmd, in FluidSurfaceCamera camera, in SmokeRenderSource source, int index)
        {
            SolverCore core = source.core;
            int capacity = core.DiffuseParticleCapacity;
            int shadowSize = Mathf.Clamp(source.settings.shadowResolution, 16, 1024);
            Buffers b = buffers[index];
            b.Ensure(capacity, shadowSize);

            LightBasis(camera, out Vector3 right, out Vector3 up, out Vector3 forward);
            ComputeShader c = compute;
            cmd.SetComputeIntParam(c, Ids.DiffuseCapacity, capacity);
            cmd.SetComputeIntParam(c, Ids.SortCount, b.sortCount);
            cmd.SetComputeMatrixParam(c, Ids.SolverToWorld, source.solverToWorld);
            cmd.SetComputeMatrixParam(c, Ids.WorldToView, camera.view);
            cmd.SetComputeFloatParam(c, Ids.MinEyeDepth, camera.near);
            cmd.SetComputeVectorParam(c, Ids.LightRight, right);
            cmd.SetComputeVectorParam(c, Ids.LightUp, up);
            cmd.SetComputeVectorParam(c, Ids.LightForward, forward);
            cmd.SetComputeIntParam(c, Ids.ShadowSize, shadowSize);
            cmd.SetComputeFloatParam(c, Ids.ShadowRadius, SpriteRadius(source));
            cmd.SetComputeFloatParam(c, Ids.Extinction, Mathf.Max(source.settings.extinction, 0f));

            cmd.SetComputeBufferParam(c, clearBoundsKernel, Ids.LightBounds, b.lightBounds);
            cmd.DispatchCompute(c, clearBoundsKernel, 1, 1, 1);

            cmd.SetComputeBufferParam(c, keysKernel, Ids.DiffuseParticles, core.DiffuseBuffer);
            cmd.SetComputeBufferParam(c, keysKernel, Ids.SortPairs, b.sortPairs);
            cmd.SetComputeBufferParam(c, keysKernel, Ids.LightBounds, b.lightBounds);
            cmd.DispatchCompute(c, keysKernel, SolverShaders.GroupCount(b.sortCount), 1, 1);

            RecordSort(cmd, b);

            int texels = shadowSize * shadowSize;
            cmd.SetComputeBufferParam(c, shadowClearKernel, Ids.ShadowMap, b.shadowMap);
            cmd.DispatchCompute(c, shadowClearKernel, SolverShaders.GroupCount(texels), 1, 1);
            cmd.SetComputeBufferParam(c, shadowSplatKernel, Ids.DiffuseParticles, core.DiffuseBuffer);
            cmd.SetComputeBufferParam(c, shadowSplatKernel, Ids.LightBounds, b.lightBounds);
            cmd.SetComputeBufferParam(c, shadowSplatKernel, Ids.ShadowMap, b.shadowMap);
            cmd.DispatchCompute(c, shadowSplatKernel, SolverShaders.GroupCount(Mathf.Max(capacity, 1)), 1, 1);
            foreach (int kernel in new[] { filterXKernel, filterYKernel })
            {
                cmd.SetComputeBufferParam(c, kernel, Ids.LightBounds, b.lightBounds);
                cmd.SetComputeBufferParam(c, kernel, Ids.ShadowMap, b.shadowMap);
                cmd.SetComputeBufferParam(c, kernel, Ids.ShadowTemp, b.shadowTemp);
                cmd.DispatchCompute(c, kernel, SolverShaders.GroupCount(texels), 1, 1);
            }
            cmd.SetComputeBufferParam(c, shadeKernel, Ids.DiffuseParticles, core.DiffuseBuffer);
            cmd.SetComputeBufferParam(c, shadeKernel, Ids.LightBounds, b.lightBounds);
            cmd.SetComputeBufferParam(c, shadeKernel, Ids.ShadowMap, b.shadowMap);
            cmd.SetComputeBufferParam(c, shadeKernel, Ids.SmokeLight, b.light);
            cmd.DispatchCompute(c, shadeKernel, SolverShaders.GroupCount(Mathf.Max(capacity, 1)), 1, 1);
        }

        // Bitonic sort of the pairs: blocks in shared memory first, then for every larger stage the steps across
        // blocks one dispatch each and the steps within the blocks in one.
        void RecordSort(CommandBuffer cmd, Buffers b)
        {
            ComputeShader c = compute;
            int blocks = b.sortCount / SortBlock;
            cmd.SetComputeBufferParam(c, sortLocalKernel, Ids.SortPairs, b.sortPairs);
            cmd.DispatchCompute(c, sortLocalKernel, blocks, 1, 1);
            cmd.SetComputeBufferParam(c, sortGlobalKernel, Ids.SortPairs, b.sortPairs);
            cmd.SetComputeBufferParam(c, sortMergeKernel, Ids.SortPairs, b.sortPairs);
            for (int k = 2 * SortBlock; k <= b.sortCount; k <<= 1)
            {
                cmd.SetComputeIntParam(c, Ids.SortK, k);
                for (int j = k >> 1; j >= SortBlock; j >>= 1)
                {
                    cmd.SetComputeIntParam(c, Ids.SortJ, j);
                    cmd.DispatchCompute(c, sortGlobalKernel, SolverShaders.GroupCount(b.sortCount / 2), 1, 1);
                }
                cmd.DispatchCompute(c, sortMergeKernel, blocks, 1, 1);
            }
        }

        // The eye depth of the scene per pixel of the smoke buffer, read by every sprite over that pixel.
        void RecordSceneDepth(CommandBuffer cmd, in FluidSurfaceCamera camera, RenderTargetIdentifier sceneDepth,
            int bufferWidth, int bufferHeight)
        {
            MaterialPropertyBlock p = depthProperties;
            p.SetVector(Ids.SmokeCamera, new Vector4(camera.near, camera.far, camera.orthographic ? 1f : 0f, 0f));
            p.SetVector(Ids.SmokeZBufferParams, FluidSurfacePipeline.ZBufferParams(camera.near, camera.far));
            p.SetVector(Ids.SmokeDepthScale, new Vector4((float)camera.width / bufferWidth,
                (float)camera.height / bufferHeight, camera.width - 1, camera.height - 1));
            cmd.SetGlobalTexture(Ids.SmokeSceneDepth, sceneDepth);
            cmd.GetTemporaryRT(Ids.SmokeEyeDepth, bufferWidth, bufferHeight, 0, FilterMode.Point,
                RenderTextureFormat.RFloat);
            cmd.SetRenderTarget(Ids.SmokeEyeDepth);
            cmd.DrawProcedural(Matrix4x4.identity, material, SceneDepthPass, MeshTopology.Triangles, 3, 1, p);
            cmd.SetGlobalTexture(Ids.SmokeEyeDepth, Ids.SmokeEyeDepth);
        }

        /// <summary>
        /// Draws the sprites of renderer <paramref name="index"/> in the order of its last <see cref="RecordLight"/>
        /// into the bound render target; they fade where they meet the scene (<see cref="RecordSceneDepth"/>).
        /// </summary>
        void RecordDraw(CommandBuffer cmd, in FluidSurfaceCamera camera, in SmokeRenderSource source, int index)
        {
            Buffers b = buffers[index];
            if (b.sortPairs == null)
                return;
            SmokeSettings s = source.settings;
            float radius = SpriteRadius(source);
            MaterialPropertyBlock p = properties[index];
            p.SetBuffer(Ids.DiffuseParticles, source.core.DiffuseBuffer);
            p.SetBuffer(Ids.SortPairs, b.sortPairs);
            p.SetBuffer(Ids.SmokeLight, b.light);
            p.SetMatrix(Ids.SolverToWorld, source.solverToWorld);
            p.SetMatrix(Ids.WorldToView, camera.view);
            p.SetMatrix(Ids.SmokeProjection, GL.GetGPUProjectionMatrix(camera.projection, true));
            p.SetVector(Ids.SmokeSprite, new Vector4(radius, Mathf.Max(s.growth, 1f), Mathf.Clamp01(s.opacity),
                Mathf.Max(s.softness * radius, 1e-6f)));
            p.SetVector(Ids.SmokeColor, s.color.linear);
            p.SetVector(Ids.SmokeLightColor, camera.lightDirection.sqrMagnitude > 1e-12f
                ? (Vector4)camera.lightColor
                : Vector4.zero);
            p.SetVector(Ids.SmokeAmbient, 0.5f * (camera.ambientSky + camera.ambientGround));
            cmd.DrawProcedural(Matrix4x4.identity, material, SpritePass, MeshTopology.Triangles, 6, b.sortCount, p);
        }

        public void Dispose()
        {
            foreach (Buffers b in buffers)
                b.Dispose();
            RenderingUtility.DestroyRuntimeObject(material);
        }
    }
}
