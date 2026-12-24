using System;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver.Rendering
{
    /// <summary>One renderer's foam: its solver and appearance.</summary>
    struct FoamRenderSource
    {
        public SolverCore core;
        public Matrix4x4 solverToWorld;
        public FoamAppearance appearance;
    }

    /// <summary>Which particles are drawn: bubbles before the liquid's surface, foam and spray after it.</summary>
    enum FoamLayer
    {
        BelowSurface,
        AboveSurface,
    }

    /// <summary>
    /// Draws the foam particles as sprites (FoamSprites.shader) into the bound color target, tested against the bound
    /// depth. All of them have nearly the same color, so they are not sorted. Records into a command buffer, so the render
    /// graph pass and the tests share it.
    /// </summary>
    sealed class FoamPipeline : IDisposable
    {
        static class Ids
        {
            public static readonly int SolverToWorld = Shader.PropertyToID("_SolverToWorld");
            public static readonly int WorldToView = Shader.PropertyToID("_WorldToView");
            public static readonly int Projection = Shader.PropertyToID("_FoamProjection");
            public static readonly int Sprite = Shader.PropertyToID("_FoamSprite");
            public static readonly int Color = Shader.PropertyToID("_FoamColor");
            public static readonly int Light = Shader.PropertyToID("_FoamLight");
            public static readonly int Ambient = Shader.PropertyToID("_FoamAmbient");
            public static readonly int View = Shader.PropertyToID("_FoamView");
            public static readonly int Below = Shader.PropertyToID("_FoamBelow");
        }

        readonly Material material;
        readonly MaterialPropertyBlock properties = new();

        public FoamPipeline()
        {
            material = new Material(SolverShaders.LoadShader(SolverShaders.FoamSpritesPath))
            {
                name = "UnifiedSolver.FoamSprites",
                hideFlags = HideFlags.HideAndDontSave,
            };
        }

        public void Record(CommandBuffer cmd, in FluidSurfaceCamera camera, in FoamRenderSource source, FoamLayer layer)
        {
            FoamAppearance look = source.appearance;
            float particleRadius = source.core.Settings.particleRadius * SmokePipeline.WorldScale(source.solverToWorld);
            // Half of the sky's and the ground's light, and the main light as on a small white ball seen from anywhere.
            Color ambient = 0.5f * (camera.ambientSky + camera.ambientGround);
            MaterialPropertyBlock p = properties;
            p.Clear();
            p.SetBuffer(ShaderIds.FoamParticles, source.core.Foam.Particles);
            p.SetMatrix(Ids.SolverToWorld, source.solverToWorld);
            p.SetMatrix(Ids.WorldToView, camera.view);
            p.SetMatrix(Ids.Projection, GL.GetGPUProjectionMatrix(camera.projection, true));
            p.SetVector(Ids.Sprite, new Vector4(look.size * particleRadius, look.opacity, look.streak,
                0.5f * particleRadius));
            p.SetVector(Ids.Color, look.color.linear);
            p.SetVector(Ids.Light, 0.6f * camera.lightColor);
            p.SetVector(Ids.Ambient, ambient);
            // Size of a pixel at eye depth 1, or anywhere in an orthographic view.
            p.SetVector(Ids.View, new Vector4(2f / (camera.projection.m11 * camera.height), camera.near,
                camera.orthographic ? 1f : 0f, 0f));
            p.SetFloat(Ids.Below, layer == FoamLayer.BelowSurface ? 1f : 0f);
            cmd.DrawProcedural(Matrix4x4.identity, material, 0, MeshTopology.Triangles, 6, source.core.Foam.Capacity, p);
        }

        public void Dispose() => RenderingUtility.DestroyRuntimeObject(material);
    }
}
