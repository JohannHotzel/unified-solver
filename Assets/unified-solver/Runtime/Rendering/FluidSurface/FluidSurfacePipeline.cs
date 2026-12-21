using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver.Rendering
{
    /// <summary>The camera a fluid surface is rendered for.</summary>
    struct FluidSurfaceCamera
    {
        public Matrix4x4 view;          // world to view (Camera.worldToCameraMatrix)
        public Matrix4x4 projection;    // Camera.projectionMatrix, not adjusted for the graphics API
        public float near;
        public float far;
        public bool orthographic;
        public int width;               // camera target
        public int height;
        public Vector3 lightDirection;  // towards the main light, world space; zero without one
        public Color lightColor;
        public Color ambientSky;
        public Color ambientGround;

        public static FluidSurfaceCamera From(Camera camera, int width, int height)
        {
            var result = new FluidSurfaceCamera
            {
                view = camera.worldToCameraMatrix,
                projection = camera.projectionMatrix,
                near = camera.nearClipPlane,
                far = camera.farClipPlane,
                orthographic = camera.orthographic,
                width = width,
                height = height,
            };
            result.SetAmbient(RenderSettings.ambientProbe);
            return result;
        }

        public void SetAmbient(SphericalHarmonicsL2 probe)
        {
            var directions = new[] { Vector3.up, Vector3.down };
            var colors = new Color[2];
            probe.Evaluate(directions, colors);
            ambientSky = colors[0];
            ambientGround = colors[1];
        }
    }

    /// <summary>
    /// Render targets of one frame, owned by the caller (the render graph, or a test). The fluid buffers share one
    /// size, the camera targets another.
    /// </summary>
    struct FluidSurfaceTargets
    {
        public RenderTargetIdentifier cameraColor;   // composited into
        public RenderTargetIdentifier cameraDepth;   // depth tested and written by the composite
        public RenderTargetIdentifier sceneDepth;    // the scene's depth as a texture
        public RenderTargetIdentifier background;    // copy of the camera colour, the refracted background
        public RenderTargetIdentifier depthA;        // RFloat, random write: splatted, then smoothed eye depth
        public RenderTargetIdentifier depthB;        // RFloat, random write
        public RenderTargetIdentifier index;         // R8 UNorm: renderer index per pixel
        public RenderTargetIdentifier depthBuffer;   // depth buffer for the splats
        public RenderTargetIdentifier optical;       // ARGBHalf: absorption x length, length
        public RenderTargetIdentifier colored;       // ARGBHalf: fluid colour x absorption x length, absorption x length
        public RenderTargetIdentifier normals;       // ARGBHalf, random write
        public int bufferWidth;
        public int bufferHeight;
    }

    /// <summary>One renderer's fluid: its solver, kernels and settings.</summary>
    struct FluidSurfaceSource
    {
        public SolverCore core;
        public GraphicsBuffer ellipsoids;
        public Matrix4x4 solverToWorld;
        public FluidSurfaceSettings settings;
        public IReadOnlyList<FluidGroupAppearance> groupAppearances;
    }

    /// <summary>
    /// The screen-space passes of the fluid surface (van der Laan et al. 2009 with the ellipsoids of PBF §7): splat
    /// depth, thickness, curvature flow, normals and composite. Records into a command buffer with the targets it is
    /// given, so the render graph pass and the tests share it.
    /// </summary>
    sealed class FluidSurfacePipeline : IDisposable
    {
        public const int MaxRenderers = 8;
        public const int MaxAppearances = 8;

        // Passes of FluidSurface.shader.
        const int DepthPass = 0;
        const int ThicknessPass = 1;
        const int CompositePass = 2;

        static class Ids
        {
            public static readonly int ProjParams = Shader.PropertyToID("_FluidProjParams");
            public static readonly int OrthoParams = Shader.PropertyToID("_FluidOrthoParams");
            public static readonly int CameraParams = Shader.PropertyToID("_FluidCameraParams");
            public static readonly int ZBufferParams = Shader.PropertyToID("_FluidZBufferParams");
            public static readonly int BufferSize = Shader.PropertyToID("_FluidBufferSize");
            public static readonly int ScreenSize = Shader.PropertyToID("_FluidScreenSize");
            public static readonly int ProjMatrix = Shader.PropertyToID("_FluidProjMatrix");
            public static readonly int InvViewMatrix = Shader.PropertyToID("_FluidInvViewMatrix");
            public static readonly int SceneDepth = Shader.PropertyToID("_FluidSceneDepth");
            public static readonly int LightDirection = Shader.PropertyToID("_FluidLightDirection");
            public static readonly int LightColor = Shader.PropertyToID("_FluidLightColor");
            public static readonly int AmbientSky = Shader.PropertyToID("_FluidAmbientSky");
            public static readonly int AmbientGround = Shader.PropertyToID("_FluidAmbientGround");
            public static readonly int RendererParams = Shader.PropertyToID("_FluidRendererParams");
            public static readonly int Shading = Shader.PropertyToID("_FluidShading");
            public static readonly int CompositeParams = Shader.PropertyToID("_FluidCompositeParams");

            public static readonly int Ellipsoids = Shader.PropertyToID("_Ellipsoids");
            public static readonly int SolverToView = Shader.PropertyToID("_SolverToView");
            public static readonly int RendererIndex = Shader.PropertyToID("_RendererIndex");
            public static readonly int ThicknessSigma = Shader.PropertyToID("_ThicknessSigma");
            public static readonly int ThicknessVolume = Shader.PropertyToID("_ThicknessVolume");
            public static readonly int DefaultAbsorption = Shader.PropertyToID("_DefaultAbsorption");
            public static readonly int DefaultFluidColor = Shader.PropertyToID("_DefaultFluidColor");
            public static readonly int AppearanceCount = Shader.PropertyToID("_AppearanceCount");
            public static readonly int AppearanceGroups = Shader.PropertyToID("_AppearanceGroups");
            public static readonly int AppearanceAbsorption = Shader.PropertyToID("_AppearanceAbsorption");
            public static readonly int AppearanceFluidColor = Shader.PropertyToID("_AppearanceFluidColor");

            public static readonly int DepthIn = Shader.PropertyToID("_DepthIn");
            public static readonly int DepthOut = Shader.PropertyToID("_DepthOut");
            public static readonly int IndexIn = Shader.PropertyToID("_IndexIn");
            public static readonly int NormalsOut = Shader.PropertyToID("_NormalsOut");

            public static readonly int FluidDepth = Shader.PropertyToID("_FluidDepth");
            public static readonly int FluidIndex = Shader.PropertyToID("_FluidIndex");
            public static readonly int FluidNormals = Shader.PropertyToID("_FluidNormals");
            public static readonly int FluidOptical = Shader.PropertyToID("_FluidOptical");
            public static readonly int FluidColored = Shader.PropertyToID("_FluidColored");
            public static readonly int FluidBackground = Shader.PropertyToID("_FluidBackground");
        }

        readonly Material material;
        readonly ComputeShader smoothing;
        readonly int curvatureFlowKernel;
        readonly int normalsKernel;
        readonly MaterialPropertyBlock[] depthProperties = new MaterialPropertyBlock[MaxRenderers];
        readonly MaterialPropertyBlock[] thicknessProperties = new MaterialPropertyBlock[MaxRenderers];
        readonly Vector4[] rendererParams = new Vector4[MaxRenderers];
        readonly Vector4[] shading = new Vector4[MaxRenderers];
        readonly Vector4[] compositeParams = new Vector4[MaxRenderers];
        readonly Vector4[] appearanceGroups = new Vector4[MaxAppearances];
        readonly Vector4[] appearanceAbsorption = new Vector4[MaxAppearances];
        readonly Vector4[] appearanceColor = new Vector4[MaxAppearances];
        readonly RenderTargetIdentifier[] depthTargets = new RenderTargetIdentifier[2];
        readonly RenderTargetIdentifier[] thicknessTargets = new RenderTargetIdentifier[2];

        public FluidSurfacePipeline()
        {
            material = new Material(SolverShaders.LoadShader(SolverShaders.FluidSurfacePath))
            {
                name = "UnifiedSolver.FluidSurface",
                hideFlags = HideFlags.HideAndDontSave,
            };
            smoothing = SolverShaders.LoadCompute(SolverShaders.FluidSmoothingPath);
            curvatureFlowKernel = smoothing.FindKernel("CurvatureFlow");
            normalsKernel = smoothing.FindKernel("Normals");
            for (int i = 0; i < MaxRenderers; i++)
            {
                depthProperties[i] = new MaterialPropertyBlock();
                thicknessProperties[i] = new MaterialPropertyBlock();
            }
        }

        /// <summary>Largest iteration count among <paramref name="sources"/>: all renderers share the flow.</summary>
        public static int Iterations(IReadOnlyList<FluidSurfaceSource> sources)
        {
            int iterations = 0;
            for (int i = 0; i < Mathf.Min(sources.Count, MaxRenderers); i++)
                iterations = Mathf.Max(iterations, sources[i].settings.smoothingIterations);
            return iterations;
        }

        /// <summary>
        /// Records all passes into <paramref name="cmd"/> and returns the target that holds the smoothed eye depth
        /// (<see cref="FluidSurfaceTargets.depthA"/> or depthB).
        /// </summary>
        public RenderTargetIdentifier Record(CommandBuffer cmd, in FluidSurfaceCamera camera,
            in FluidSurfaceTargets targets, IReadOnlyList<FluidSurfaceSource> sources, bool copyBackground)
        {
            SetCamera(cmd, camera, targets);
            RecordSplat(cmd, camera, targets, sources);
            RenderTargetIdentifier depth = RecordSmoothing(cmd, targets, sources);
            RecordComposite(cmd, targets, depth, copyBackground);
            return depth;
        }

        /// <summary>The camera's shader constants for all following passes.</summary>
        public void SetCamera(CommandBuffer cmd, in FluidSurfaceCamera camera, in FluidSurfaceTargets targets)
        {
            Matrix4x4 p = camera.projection;
            // Every fluid pass renders into textures; their projection is flipped where texture v starts at the top.
            float flip = SystemInfo.graphicsUVStartsAtTop ? -1f : 1f;
            SetCameraVector(cmd, Ids.ProjParams, new Vector4(p.m00, p.m11, p.m02, p.m12));
            SetCameraVector(cmd, Ids.OrthoParams, new Vector4(p.m03, p.m13, camera.orthographic ? 1f : 0f, 0f));
            SetCameraVector(cmd, Ids.CameraParams, new Vector4(camera.near, camera.far, flip, 0f));
            SetCameraVector(cmd, Ids.ZBufferParams, ZBufferParams(camera.near, camera.far));
            SetCameraVector(cmd, Ids.BufferSize, new Vector4(targets.bufferWidth, targets.bufferHeight,
                1f / targets.bufferWidth, 1f / targets.bufferHeight));
            SetCameraVector(cmd, Ids.ScreenSize, new Vector4(camera.width, camera.height, 1f / camera.width,
                1f / camera.height));
            cmd.SetGlobalMatrix(Ids.ProjMatrix, p);
            cmd.SetGlobalMatrix(Ids.InvViewMatrix, camera.view.inverse);
            cmd.SetGlobalTexture(Ids.SceneDepth, targets.sceneDepth);
            cmd.SetGlobalVector(Ids.LightDirection, camera.lightDirection);
            cmd.SetGlobalVector(Ids.LightColor, camera.lightColor);
            cmd.SetGlobalVector(Ids.AmbientSky, camera.ambientSky);
            cmd.SetGlobalVector(Ids.AmbientGround, camera.ambientGround);
        }

        /// <summary>
        /// Splats the ellipsoids into <see cref="FluidSurfaceTargets.depthA"/> and the renderer index, and adds up
        /// the thickness (§3.1, §3.3). Needs <see cref="SetCamera"/> first.
        /// </summary>
        public void RecordSplat(CommandBuffer cmd, in FluidSurfaceCamera camera, in FluidSurfaceTargets targets,
            IReadOnlyList<FluidSurfaceSource> sources)
        {
            int count = Mathf.Min(sources.Count, MaxRenderers);

            // Nearest ellipsoid per pixel, with the renderer index.
            depthTargets[0] = targets.depthA;
            depthTargets[1] = targets.index;
            cmd.SetRenderTarget(depthTargets, targets.depthBuffer);
            cmd.ClearRenderTarget(true, true, Color.clear);
            for (int i = 0; i < count; i++)
            {
                FluidSurfaceSource s = sources[i];
                if (s.ellipsoids == null || s.core.ActiveCount == 0)
                    continue;
                MaterialPropertyBlock p = depthProperties[i];
                p.SetBuffer(Ids.Ellipsoids, s.ellipsoids);
                p.SetBuffer(ShaderIds.ActiveSlots, s.core.ActiveSlotBuffer);
                p.SetMatrix(Ids.SolverToView, camera.view * s.solverToWorld);
                p.SetFloat(Ids.RendererIndex, i);
                cmd.DrawProcedural(Matrix4x4.identity, material, DepthPass, MeshTopology.Triangles, 6,
                    s.core.ActiveCount, p);
            }

            // Every particle's volume of fluid, a lattice cell (2r)^3, spread over a Gaussian, with its absorption
            // and colour.
            thicknessTargets[0] = targets.optical;
            thicknessTargets[1] = targets.colored;
            cmd.SetRenderTarget(thicknessTargets, targets.depthBuffer);
            cmd.ClearRenderTarget(false, true, Color.clear);
            for (int i = 0; i < count; i++)
            {
                FluidSurfaceSource s = sources[i];
                if (s.core.ActiveCount == 0)
                    continue;
                MaterialPropertyBlock p = thicknessProperties[i];
                p.SetBuffer(ShaderIds.Positions, s.core.PositionBuffer);
                p.SetBuffer(ShaderIds.Phases, s.core.PhaseBuffer);
                p.SetBuffer(ShaderIds.ActiveSlots, s.core.ActiveSlotBuffer);
                p.SetMatrix(Ids.SolverToView, camera.view * s.solverToWorld);
                float r = s.core.Settings.particleRadius;
                p.SetFloat(Ids.ThicknessSigma, s.settings.thicknessSpread * r);
                p.SetFloat(Ids.ThicknessVolume, 8f * r * r * r);
                SetAppearances(p, s);
                cmd.DrawProcedural(Matrix4x4.identity, material, ThicknessPass, MeshTopology.Triangles, 6,
                    s.core.ActiveCount, p);
            }
        }

        /// <summary>
        /// Smooths the eye depth in <see cref="FluidSurfaceTargets.depthA"/> by curvature flow (§3.2) and computes
        /// the normals. Returns the target that holds the result. Needs <see cref="SetCamera"/> first.
        /// </summary>
        public RenderTargetIdentifier RecordSmoothing(CommandBuffer cmd, in FluidSurfaceTargets targets,
            IReadOnlyList<FluidSurfaceSource> sources)
        {
            int count = Mathf.Min(sources.Count, MaxRenderers);
            int iterations = Iterations(sources);
            for (int i = 0; i < MaxRenderers; i++)
            {
                rendererParams[i] = Vector4.zero;
                shading[i] = Vector4.zero;
                compositeParams[i] = Vector4.zero;
            }
            for (int i = 0; i < count; i++)
            {
                FluidSurfaceSettings settings = sources[i].settings;
                float r = sources[i].core.Settings.particleRadius;
                float length = settings.smoothingLength * r;
                float dt = iterations > 0 ? length * length / iterations : 0f;
                float threshold = settings.discontinuityThreshold * r;
                rendererParams[i] = new Vector4(dt, threshold, r, 0f);
                shading[i] = new Vector4(settings.fresnel, settings.refraction, settings.specular, settings.shininess);
                compositeParams[i] = new Vector4(threshold, settings.maxRefractionThickness, (float)settings.debugView,
                    0f);
            }
            cmd.SetComputeVectorArrayParam(smoothing, Ids.RendererParams, rendererParams);
            int groupsX = (targets.bufferWidth + 7) / 8;
            int groupsY = (targets.bufferHeight + 7) / 8;
            RenderTargetIdentifier current = targets.depthA;
            RenderTargetIdentifier next = targets.depthB;
            cmd.SetComputeTextureParam(smoothing, curvatureFlowKernel, Ids.IndexIn, targets.index);
            for (int k = 0; k < iterations; k++)
            {
                cmd.SetComputeTextureParam(smoothing, curvatureFlowKernel, Ids.DepthIn, current);
                cmd.SetComputeTextureParam(smoothing, curvatureFlowKernel, Ids.DepthOut, next);
                cmd.DispatchCompute(smoothing, curvatureFlowKernel, groupsX, groupsY, 1);
                (current, next) = (next, current);
            }
            cmd.SetComputeTextureParam(smoothing, normalsKernel, Ids.DepthIn, current);
            cmd.SetComputeTextureParam(smoothing, normalsKernel, Ids.IndexIn, targets.index);
            cmd.SetComputeTextureParam(smoothing, normalsKernel, Ids.NormalsOut, targets.normals);
            cmd.DispatchCompute(smoothing, normalsKernel, groupsX, groupsY, 1);
            return current;
        }

        /// <summary>
        /// Shades the smoothed surface in <paramref name="depth"/> into the camera target (§3.5), over the background
        /// as it was before; with <paramref name="copyBackground"/> it copies the camera colour into
        /// <see cref="FluidSurfaceTargets.background"/> first. Needs <see cref="RecordSmoothing"/> first.
        /// </summary>
        public void RecordComposite(CommandBuffer cmd, in FluidSurfaceTargets targets, RenderTargetIdentifier depth,
            bool copyBackground)
        {
            if (copyBackground)
                cmd.CopyTexture(targets.cameraColor, targets.background);
            cmd.SetGlobalVectorArray(Ids.Shading, shading);
            cmd.SetGlobalVectorArray(Ids.CompositeParams, compositeParams);
            cmd.SetGlobalTexture(Ids.FluidDepth, depth);
            cmd.SetGlobalTexture(Ids.FluidIndex, targets.index);
            cmd.SetGlobalTexture(Ids.FluidNormals, targets.normals);
            cmd.SetGlobalTexture(Ids.FluidOptical, targets.optical);
            cmd.SetGlobalTexture(Ids.FluidColored, targets.colored);
            cmd.SetGlobalTexture(Ids.FluidBackground, targets.background);
            cmd.SetRenderTarget(targets.cameraColor, targets.cameraDepth);
            cmd.DrawProcedural(Matrix4x4.identity, material, CompositePass, MeshTopology.Triangles, 3);
        }

        // For the shader passes as a global, and set on the smoothing kernels explicitly.
        void SetCameraVector(CommandBuffer cmd, int id, Vector4 value)
        {
            cmd.SetGlobalVector(id, value);
            cmd.SetComputeVectorParam(smoothing, id, value);
        }

        void SetAppearances(MaterialPropertyBlock p, in FluidSurfaceSource s)
        {
            FluidAppearance a = s.settings.appearance;
            p.SetVector(Ids.DefaultAbsorption, a.absorption);
            p.SetVector(Ids.DefaultFluidColor, a.color);
            int n = 0;
            if (s.groupAppearances != null)
            {
                foreach (FluidGroupAppearance g in s.groupAppearances)
                {
                    if (n == MaxAppearances)
                        break;
                    appearanceGroups[n] = new Vector4(g.group, 0f, 0f, 0f);
                    appearanceAbsorption[n] = g.appearance.absorption;
                    appearanceColor[n] = g.appearance.color;
                    n++;
                }
            }
            for (int i = n; i < MaxAppearances; i++)
            {
                appearanceGroups[i] = new Vector4(-1f, 0f, 0f, 0f);
                appearanceAbsorption[i] = Vector4.zero;
                appearanceColor[i] = Vector4.zero;
            }
            p.SetFloat(Ids.AppearanceCount, n);
            p.SetVectorArray(Ids.AppearanceGroups, appearanceGroups);
            p.SetVectorArray(Ids.AppearanceAbsorption, appearanceAbsorption);
            p.SetVectorArray(Ids.AppearanceFluidColor, appearanceColor);
        }

        /// <summary>URP's _ZBufferParams for a camera (UniversalRenderPipeline.SetPerCameraShaderVariables).</summary>
        public static Vector4 ZBufferParams(float near, float far)
        {
            float invNear = Mathf.Approximately(near, 0f) ? 0f : 1f / near;
            float invFar = Mathf.Approximately(far, 0f) ? 0f : 1f / far;
            float zc0 = 1f - far * invNear;
            float zc1 = far * invNear;
            var zBufferParams = new Vector4(zc0, zc1, zc0 * invFar, zc1 * invFar);
            if (SystemInfo.usesReversedZBuffer)
            {
                zBufferParams.y += zBufferParams.x;
                zBufferParams.x = -zBufferParams.x;
                zBufferParams.w += zBufferParams.z;
                zBufferParams.z = -zBufferParams.z;
            }
            return zBufferParams;
        }

        public void Dispose()
        {
            RenderingUtility.DestroyRuntimeObject(material);
        }
    }
}
