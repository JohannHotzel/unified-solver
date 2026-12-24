using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Experimental.Rendering;
using UnityEngine.Rendering;
using UnityEngine.Rendering.RenderGraphModule;
using UnityEngine.Rendering.Universal;

namespace UnifiedSolver.Rendering
{
    /// <summary>
    /// Keeps track of the enabled <see cref="SmokeRenderer"/>s and adds the smoke pass to every game and scene view
    /// camera of the Universal Render Pipeline while there is at least one, like the fluid surface pass.
    /// </summary>
    static class SmokeRendering
    {
        static readonly List<SmokeRenderer> renderers = new();
        static SmokeRenderPass pass;
        static SmokePipeline pipeline;

        public static void Register(SmokeRenderer renderer)
        {
            if (renderers.Contains(renderer))
                return;
            renderers.Add(renderer);
            if (renderers.Count == 1)
            {
                pipeline = new SmokePipeline();
                pass = new SmokeRenderPass(pipeline);
                RenderPipelineManager.beginCameraRendering += OnBeginCameraRendering;
            }
        }

        public static void Unregister(SmokeRenderer renderer)
        {
            if (!renderers.Remove(renderer) || renderers.Count > 0)
                return;
            RenderPipelineManager.beginCameraRendering -= OnBeginCameraRendering;
            pipeline?.Dispose();
            pipeline = null;
            pass = null;
        }

        /// <summary>
        /// The smoke ready to draw on the layers of <paramref name="cullingMask"/> (a renderer is on the layer of its
        /// GameObject), at most <see cref="SmokePipeline.MaxRenderers"/>.
        /// </summary>
        public static void CollectSources(List<SmokeRenderSource> sources, int cullingMask)
        {
            sources.Clear();
            foreach (SmokeRenderer renderer in renderers)
            {
                if (sources.Count == SmokePipeline.MaxRenderers)
                    break;
                if ((cullingMask & (1 << renderer.gameObject.layer)) != 0 &&
                    renderer.TryGetSource(out SmokeRenderSource source))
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

    /// <summary>The smoke as a pass of the Universal Render Pipeline's render graph, after the transparents.</summary>
    sealed class SmokeRenderPass : ScriptableRenderPass
    {
        sealed class PassData
        {
            public SmokePipeline pipeline;
            public FluidSurfaceCamera camera;
            public readonly List<SmokeRenderSource> sources = new();
            public TextureHandle color;
            public TextureHandle sceneDepth;
            public TextureHandle accumulation;
            public int bufferWidth;
            public int bufferHeight;
        }

        readonly SmokePipeline pipeline;
        readonly List<SmokeRenderSource> sources = new();

        public SmokeRenderPass(SmokePipeline pipeline)
        {
            this.pipeline = pipeline;
            profilingSampler = new ProfilingSampler("UnifiedSolver.Smoke");
            // Smoke is translucent and drawn back to front over everything else, liquids and transparents included.
            renderPassEvent = RenderPassEvent.AfterRenderingTransparents;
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
            if (!color.IsValid())
                return;
            // The sprites fade against the camera's depth attachment, which holds the depth of the fluid surface as
            // well; a multisampled one cannot be loaded, then the copy of the opaque depth.
            bool loadable = depth.IsValid() && renderGraph.GetTextureDesc(depth).msaaSamples == MSAASamples.None;
            TextureHandle sceneDepth = loadable ? depth : resourceData.cameraDepthTexture;
            if (!sceneDepth.IsValid())
                return;

            SmokeRendering.CollectSources(sources, cameraData.camera.cullingMask);
            if (sources.Count == 0)
                return;

            TextureDesc colorDesc = renderGraph.GetTextureDesc(color);
            // The buffer is shared: the finest resolution any renderer asks for applies.
            float scale = 0f;
            foreach (SmokeRenderSource s in sources)
            {
                scale = Mathf.Max(scale, Mathf.Min(Mathf.Clamp(s.settings.resolutionScale, 0.25f, 1f),
                    (float)Mathf.Max(s.settings.maxLines, 64) / colorDesc.height));
            }
            int bufferWidth = Mathf.Max(1, Mathf.RoundToInt(colorDesc.width * scale));
            int bufferHeight = Mathf.Max(1, Mathf.RoundToInt(colorDesc.height * scale));
            var camera = new FluidSurfaceCamera
            {
                view = cameraData.GetViewMatrix(),
                projection = cameraData.GetProjectionMatrix(),
                near = cameraData.camera.nearClipPlane,
                far = cameraData.camera.farClipPlane,
                orthographic = cameraData.camera.orthographic,
                width = colorDesc.width,
                height = colorDesc.height,
            };
            camera.SetAmbient(RenderSettings.ambientProbe);
            if (lightData.mainLightIndex >= 0 && lightData.mainLightIndex < lightData.visibleLights.Length)
            {
                VisibleLight light = lightData.visibleLights[lightData.mainLightIndex];
                camera.lightDirection = -(Vector3)light.localToWorldMatrix.GetColumn(2);
                camera.lightColor = light.finalColor;
            }

            using IUnsafeRenderGraphBuilder builder =
                renderGraph.AddUnsafePass("UnifiedSolver.Smoke", out PassData data, profilingSampler);
            data.pipeline = pipeline;
            data.camera = camera;
            data.sources.Clear();
            data.sources.AddRange(sources);
            data.color = color;
            data.sceneDepth = sceneDepth;
            data.bufferWidth = bufferWidth;
            data.bufferHeight = bufferHeight;
            data.accumulation = renderGraph.CreateTexture(new TextureDesc(bufferWidth, bufferHeight)
            {
                name = "UnifiedSolver.SmokeAccumulation",
                format = GraphicsFormat.R16G16B16A16_SFloat,
                filterMode = FilterMode.Bilinear,
                wrapMode = TextureWrapMode.Clamp,
                clearBuffer = false,
            });
            builder.UseTexture(data.color, AccessFlags.ReadWrite);
            builder.UseTexture(data.sceneDepth, AccessFlags.Read);
            builder.UseTexture(data.accumulation, AccessFlags.ReadWrite);
            builder.AllowPassCulling(false);
            builder.AllowGlobalStateModification(true);
            builder.SetRenderFunc(static (PassData d, UnsafeGraphContext context) =>
            {
                CommandBuffer cmd = CommandBufferHelpers.GetNativeCommandBuffer(context.cmd);
                d.pipeline.Record(cmd, d.camera, d.color, d.sceneDepth, d.accumulation, d.bufferWidth,
                    d.bufferHeight, d.sources);
            });
        }
    }
}
