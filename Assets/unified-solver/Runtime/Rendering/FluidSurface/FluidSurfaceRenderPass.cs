using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Experimental.Rendering;
using UnityEngine.Rendering;
using UnityEngine.Rendering.RenderGraphModule;
using UnityEngine.Rendering.Universal;

namespace UnifiedSolver.Rendering
{
    /// <summary>
    /// Keeps track of the enabled <see cref="FluidSurfaceRenderer"/>s and adds the fluid pass to every game and scene
    /// view camera of the Universal Render Pipeline while there is at least one. The pass is enqueued from
    /// <see cref="RenderPipelineManager.beginCameraRendering"/>, so the renderer asset needs no feature.
    /// </summary>
    static class FluidSurfaceRendering
    {
        static readonly List<FluidSurfaceRenderer> renderers = new();
        static FluidSurfaceRenderPass pass;
        static FluidSurfacePipeline pipeline;

        public static void Register(FluidSurfaceRenderer renderer)
        {
            if (renderers.Contains(renderer))
                return;
            renderers.Add(renderer);
            if (renderers.Count == 1)
            {
                pipeline = new FluidSurfacePipeline();
                pass = new FluidSurfaceRenderPass(pipeline);
                RenderPipelineManager.beginCameraRendering += OnBeginCameraRendering;
            }
        }

        public static void Unregister(FluidSurfaceRenderer renderer)
        {
            if (!renderers.Remove(renderer) || renderers.Count > 0)
                return;
            RenderPipelineManager.beginCameraRendering -= OnBeginCameraRendering;
            pipeline?.Dispose();
            pipeline = null;
            pass = null;
        }

        /// <summary>
        /// The fluids ready to draw this frame on the layers of <paramref name="cullingMask"/> (a renderer is on the
        /// layer of its GameObject), at most <see cref="FluidSurfacePipeline.MaxRenderers"/>.
        /// </summary>
        public static void CollectSources(List<FluidSurfaceSource> sources, int cullingMask)
        {
            sources.Clear();
            foreach (FluidSurfaceRenderer renderer in renderers)
            {
                if (sources.Count == FluidSurfacePipeline.MaxRenderers)
                    break;
                if ((cullingMask & (1 << renderer.gameObject.layer)) != 0 &&
                    renderer.TryGetSource(out FluidSurfaceSource source))
                    sources.Add(source);
            }
        }

        static void OnBeginCameraRendering(ScriptableRenderContext context, Camera camera)
        {
            if (pass == null || (camera.cameraType != CameraType.Game && camera.cameraType != CameraType.SceneView))
                return;
            if (GraphicsSettings.currentRenderPipeline is not UniversalRenderPipelineAsset)
                return;
            ScriptableRenderer renderer = camera.GetUniversalAdditionalCameraData()?.scriptableRenderer;
            renderer?.EnqueuePass(pass);
        }
    }

    /// <summary>The fluid surface as a pass of the Universal Render Pipeline's render graph.</summary>
    sealed class FluidSurfaceRenderPass : ScriptableRenderPass
    {
        sealed class PassData
        {
            public FluidSurfacePipeline pipeline;
            public FluidSurfaceCamera camera;
            public readonly List<FluidSurfaceSource> sources = new();
            public bool copyBackground;
            public TextureHandle color;
            public TextureHandle depth;
            public TextureHandle sceneDepth;
            public TextureHandle background;
            public TextureHandle depthA;
            public TextureHandle depthB;
            public TextureHandle index;
            public TextureHandle depthBuffer;
            public TextureHandle optical;
            public TextureHandle colored;
            public TextureHandle normals;
            public int bufferWidth;
            public int bufferHeight;
        }

        readonly FluidSurfacePipeline pipeline;
        readonly List<FluidSurfaceSource> sources = new();

        public FluidSurfaceRenderPass(FluidSurfacePipeline pipeline)
        {
            this.pipeline = pipeline;
            profilingSampler = new ProfilingSampler("UnifiedSolver.FluidSurface");
            // Before the transparent objects: they are drawn over the fluid, which writes its depth.
            renderPassEvent = RenderPassEvent.BeforeRenderingTransparents;
            requiresIntermediateTexture = true;
            ConfigureInput(ScriptableRenderPassInput.Depth);
        }

        public override void RecordRenderGraph(RenderGraph renderGraph, ContextContainer frameData)
        {
            var resourceData = frameData.Get<UniversalResourceData>();
            var cameraData = frameData.Get<UniversalCameraData>();
            var lightData = frameData.Get<UniversalLightData>();
            if (resourceData.isActiveTargetBackBuffer)
                return;
            TextureHandle color = resourceData.activeColorTexture;
            TextureHandle depth = resourceData.activeDepthTexture;
            TextureHandle sceneDepth = resourceData.cameraDepthTexture;
            if (!color.IsValid() || !depth.IsValid() || !sceneDepth.IsValid())
                return;

            FluidSurfaceRendering.CollectSources(sources, cameraData.camera.cullingMask);
            if (sources.Count == 0)
                return;

            TextureDesc colorDesc = renderGraph.GetTextureDesc(color);
            int width = colorDesc.width;
            int height = colorDesc.height;
            // The buffers are shared: the finest resolution any renderer asks for applies.
            float scale = 0f;
            foreach (FluidSurfaceSource s in sources)
                scale = Mathf.Max(scale, Mathf.Clamp(s.settings.resolutionScale, 0.1f, 1f));
            int bufferWidth = Mathf.Max(1, Mathf.RoundToInt(width * scale));
            int bufferHeight = Mathf.Max(1, Mathf.RoundToInt(height * scale));

            var camera = new FluidSurfaceCamera
            {
                view = cameraData.GetViewMatrix(),
                projection = cameraData.GetProjectionMatrix(),
                near = cameraData.camera.nearClipPlane,
                far = cameraData.camera.farClipPlane,
                orthographic = cameraData.camera.orthographic,
                width = width,
                height = height,
            };
            camera.SetAmbient(RenderSettings.ambientProbe);
            if (lightData.mainLightIndex >= 0 && lightData.mainLightIndex < lightData.visibleLights.Length)
            {
                VisibleLight light = lightData.visibleLights[lightData.mainLightIndex];
                camera.lightDirection = -(Vector3)light.localToWorldMatrix.GetColumn(2);
                camera.lightColor = light.finalColor;
            }

            using IUnsafeRenderGraphBuilder builder =
                renderGraph.AddUnsafePass("UnifiedSolver.FluidSurface", out PassData data, profilingSampler);
            data.pipeline = pipeline;
            data.camera = camera;
            data.sources.Clear();
            data.sources.AddRange(sources);
            data.bufferWidth = bufferWidth;
            data.bufferHeight = bufferHeight;
            data.color = color;
            data.depth = depth;
            data.sceneDepth = sceneDepth;

            var backgroundDesc = new TextureDesc(colorDesc)
            {
                name = "UnifiedSolver.FluidBackground",
                msaaSamples = MSAASamples.None,
                bindTextureMS = false,
                clearBuffer = false,
                enableRandomWrite = false,
                filterMode = FilterMode.Bilinear,
                wrapMode = TextureWrapMode.Clamp,
            };
            data.copyBackground = colorDesc.msaaSamples == MSAASamples.None;
            data.background = renderGraph.CreateTexture(backgroundDesc);
            data.depthA = CreateBuffer(renderGraph, "UnifiedSolver.FluidDepthA", bufferWidth, bufferHeight,
                GraphicsFormat.R32_SFloat, randomWrite: true, FilterMode.Point);
            data.depthB = CreateBuffer(renderGraph, "UnifiedSolver.FluidDepthB", bufferWidth, bufferHeight,
                GraphicsFormat.R32_SFloat, randomWrite: true, FilterMode.Point);
            data.index = CreateBuffer(renderGraph, "UnifiedSolver.FluidIndex", bufferWidth, bufferHeight,
                GraphicsFormat.R8_UNorm, randomWrite: false, FilterMode.Point);
            data.optical = CreateBuffer(renderGraph, "UnifiedSolver.FluidOptical", bufferWidth, bufferHeight,
                GraphicsFormat.R16G16B16A16_SFloat, randomWrite: false, FilterMode.Bilinear);
            data.colored = CreateBuffer(renderGraph, "UnifiedSolver.FluidColored", bufferWidth, bufferHeight,
                GraphicsFormat.R16G16B16A16_SFloat, randomWrite: false, FilterMode.Bilinear);
            data.normals = CreateBuffer(renderGraph, "UnifiedSolver.FluidNormals", bufferWidth, bufferHeight,
                GraphicsFormat.R16G16B16A16_SFloat, randomWrite: true, FilterMode.Point);
            var depthBufferDesc = new TextureDesc(bufferWidth, bufferHeight)
            {
                name = "UnifiedSolver.FluidDepthBuffer",
                depthBufferBits = DepthBits.Depth32,
                filterMode = FilterMode.Point,
                wrapMode = TextureWrapMode.Clamp,
                clearBuffer = false,
            };
            data.depthBuffer = renderGraph.CreateTexture(depthBufferDesc);

            builder.UseTexture(data.color, AccessFlags.ReadWrite);
            builder.UseTexture(data.depth, AccessFlags.ReadWrite);
            builder.UseTexture(data.sceneDepth, AccessFlags.Read);
            builder.UseTexture(data.background, AccessFlags.Write);
            builder.UseTexture(data.depthA, AccessFlags.Write);
            builder.UseTexture(data.depthB, AccessFlags.Write);
            builder.UseTexture(data.index, AccessFlags.Write);
            builder.UseTexture(data.optical, AccessFlags.Write);
            builder.UseTexture(data.colored, AccessFlags.Write);
            builder.UseTexture(data.normals, AccessFlags.Write);
            builder.UseTexture(data.depthBuffer, AccessFlags.Write);
            builder.AllowPassCulling(false);
            builder.AllowGlobalStateModification(true);
            builder.SetRenderFunc(static (PassData d, UnsafeGraphContext context) =>
            {
                CommandBuffer cmd = CommandBufferHelpers.GetNativeCommandBuffer(context.cmd);
                var targets = new FluidSurfaceTargets
                {
                    cameraColor = d.color,
                    cameraDepth = d.depth,
                    sceneDepth = d.sceneDepth,
                    background = d.background,
                    depthA = d.depthA,
                    depthB = d.depthB,
                    index = d.index,
                    depthBuffer = d.depthBuffer,
                    optical = d.optical,
                    colored = d.colored,
                    normals = d.normals,
                    bufferWidth = d.bufferWidth,
                    bufferHeight = d.bufferHeight,
                };
                if (!d.copyBackground)
                    cmd.Blit(d.color, d.background);
                d.pipeline.Record(cmd, d.camera, targets, d.sources, copyBackground: d.copyBackground);
            });
        }

        static TextureHandle CreateBuffer(RenderGraph renderGraph, string name, int width, int height,
            GraphicsFormat format, bool randomWrite, FilterMode filter)
        {
            var desc = new TextureDesc(width, height)
            {
                name = name,
                format = format,
                enableRandomWrite = randomWrite,
                filterMode = filter,
                wrapMode = TextureWrapMode.Clamp,
                clearBuffer = false,
            };
            return renderGraph.CreateTexture(desc);
        }
    }
}
