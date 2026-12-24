using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.RenderGraphModule;
using UnityEngine.Rendering.Universal;

namespace UnifiedSolver.Rendering
{
    /// <summary>
    /// Keeps track of the enabled <see cref="FoamRenderer"/>s and adds the foam passes to every game and scene view
    /// camera of the Universal Render Pipeline while there is at least one, like the fluid surface pass.
    /// </summary>
    static class FoamRendering
    {
        static readonly List<FoamRenderer> renderers = new();
        static FoamPipeline pipeline;
        static FoamRenderPass below;
        static FoamRenderPass above;

        public static void Register(FoamRenderer renderer)
        {
            if (renderers.Contains(renderer))
                return;
            renderers.Add(renderer);
            if (renderers.Count > 1)
                return;
            pipeline = new FoamPipeline();
            below = new FoamRenderPass(pipeline, FoamLayer.BelowSurface);
            above = new FoamRenderPass(pipeline, FoamLayer.AboveSurface);
            RenderPipelineManager.beginCameraRendering += OnBeginCameraRendering;
        }

        public static void Unregister(FoamRenderer renderer)
        {
            if (!renderers.Remove(renderer) || renderers.Count > 0)
                return;
            RenderPipelineManager.beginCameraRendering -= OnBeginCameraRendering;
            pipeline.Dispose();
            pipeline = null;
            below = above = null;
        }

        /// <summary>The foam ready to draw on the layers of <paramref name="cullingMask"/>.</summary>
        public static void CollectSources(List<FoamRenderSource> sources, int cullingMask)
        {
            sources.Clear();
            foreach (FoamRenderer renderer in renderers)
            {
                if ((cullingMask & (1 << renderer.gameObject.layer)) != 0 &&
                    renderer.TryGetSource(out FoamRenderSource source))
                    sources.Add(source);
            }
        }

        static void OnBeginCameraRendering(ScriptableRenderContext context, Camera camera)
        {
            if (camera.cameraType != CameraType.Game && camera.cameraType != CameraType.SceneView)
                return;
            if (GraphicsSettings.currentRenderPipeline is not UniversalRenderPipelineAsset)
                return;
            ScriptableRenderer renderer = camera.GetUniversalAdditionalCameraData()?.scriptableRenderer;
            renderer?.EnqueuePass(below);
            renderer?.EnqueuePass(above);
        }
    }

    /// <summary>One layer of the foam as a pass of the render graph, just before or after the fluid surface.</summary>
    sealed class FoamRenderPass : ScriptableRenderPass
    {
        sealed class PassData
        {
            public FoamPipeline pipeline;
            public FoamLayer layer;
            public FluidSurfaceCamera camera;
            public readonly List<FoamRenderSource> sources = new();
            public TextureHandle color;
            public TextureHandle depth;
        }

        readonly FoamPipeline pipeline;
        readonly FoamLayer layer;
        readonly List<FoamRenderSource> sources = new();

        public FoamRenderPass(FoamPipeline pipeline, FoamLayer layer)
        {
            this.pipeline = pipeline;
            this.layer = layer;
            profilingSampler = new ProfilingSampler($"UnifiedSolver.Foam.{layer}");
            // The fluid surface is drawn at BeforeRenderingTransparents and takes what is there as its background.
            renderPassEvent = RenderPassEvent.BeforeRenderingTransparents + (layer == FoamLayer.BelowSurface ? -1 : 1);
            requiresIntermediateTexture = true;
        }

        public override void RecordRenderGraph(RenderGraph renderGraph, ContextContainer frameData)
        {
            var resourceData = frameData.Get<UniversalResourceData>();
            var cameraData = frameData.Get<UniversalCameraData>();
            if (resourceData.isActiveTargetBackBuffer || !resourceData.activeColorTexture.IsValid() ||
                !resourceData.activeDepthTexture.IsValid())
                return;
            FoamRendering.CollectSources(sources, cameraData.camera.cullingMask);
            if (sources.Count == 0)
                return;

            TextureDesc target = renderGraph.GetTextureDesc(resourceData.activeColorTexture);
            FluidSurfaceCamera camera = FluidSurfaceCamera.From(cameraData.camera, target.width, target.height);
            camera.view = cameraData.GetViewMatrix();
            camera.projection = cameraData.GetProjectionMatrix();
            var lightData = frameData.Get<UniversalLightData>();
            if (lightData.mainLightIndex >= 0 && lightData.mainLightIndex < lightData.visibleLights.Length)
                camera.lightColor = lightData.visibleLights[lightData.mainLightIndex].finalColor;

            using IUnsafeRenderGraphBuilder builder =
                renderGraph.AddUnsafePass(profilingSampler.name, out PassData data, profilingSampler);
            data.pipeline = pipeline;
            data.layer = layer;
            data.camera = camera;
            data.sources.Clear();
            data.sources.AddRange(sources);
            data.color = resourceData.activeColorTexture;
            data.depth = resourceData.activeDepthTexture;
            builder.UseTexture(data.color, AccessFlags.ReadWrite);
            builder.UseTexture(data.depth, AccessFlags.ReadWrite);
            // The shadow map of the main light.
            builder.UseAllGlobalTextures(true);
            builder.SetRenderFunc(static (PassData d, UnsafeGraphContext context) =>
            {
                CommandBuffer cmd = CommandBufferHelpers.GetNativeCommandBuffer(context.cmd);
                cmd.SetRenderTarget(d.color, d.depth);
                foreach (FoamRenderSource source in d.sources)
                    d.pipeline.Record(cmd, d.camera, source, d.layer);
            });
        }
    }
}
