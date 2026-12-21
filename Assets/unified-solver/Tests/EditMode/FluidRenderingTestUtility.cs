using System;
using System.Collections.Generic;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.Experimental.Rendering;
using UnityEngine.Rendering;
using UnifiedSolver.Rendering;

namespace UnifiedSolver.Tests
{
    /// <summary>A vector in double precision for the CPU references of the fluid rendering tests.</summary>
    readonly struct D3
    {
        public readonly double x, y, z;

        public D3(double x, double y, double z)
        {
            this.x = x;
            this.y = y;
            this.z = z;
        }

        public static D3 operator +(D3 a, D3 b) => new(a.x + b.x, a.y + b.y, a.z + b.z);
        public static D3 operator -(D3 a, D3 b) => new(a.x - b.x, a.y - b.y, a.z - b.z);
        public static D3 operator -(D3 a) => new(-a.x, -a.y, -a.z);
        public static D3 operator *(D3 a, double s) => new(a.x * s, a.y * s, a.z * s);
        public static D3 operator *(double s, D3 a) => new(a.x * s, a.y * s, a.z * s);
        public static D3 operator /(D3 a, double s) => new(a.x / s, a.y / s, a.z / s);
        public static double Dot(D3 a, D3 b) => a.x * b.x + a.y * b.y + a.z * b.z;
        public static D3 Cross(D3 a, D3 b) => new(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
        public double Length => Math.Sqrt(Dot(this, this));
        public D3 Normalized => this / Length;
        public static implicit operator D3(Vector3 v) => new(v.x, v.y, v.z);
        public Vector3 ToVector3() => new((float)x, (float)y, (float)z);
    }

    /// <summary>
    /// Render targets, readbacks and CPU references for the fluid rendering tests. The fluid buffers have
    /// <see cref="Width"/> × <see cref="Height"/> texels, the camera target <see cref="ScreenWidth"/> ×
    /// <see cref="ScreenHeight"/>. Texel (x, y) of a readback lies at uv = ((x + 0.5) / width, (y + 0.5) / height), v up,
    /// as in the shaders.
    /// </summary>
    sealed class FluidRenderHarness : IDisposable
    {
        public const float Near = 0.05f;
        public const float Far = 100f;

        public readonly int Width, Height, ScreenWidth, ScreenHeight;
        public readonly RenderTexture DepthA, DepthB, Index, DepthBuffer, Optical, Colored, Normals;
        public readonly RenderTexture Color, CameraDepth, Background;
        public readonly Texture2D SceneDepth;
        public readonly FluidSurfacePipeline Pipeline = new();
        readonly List<UnityEngine.Object> owned = new();

        public FluidRenderHarness(int width, int height, int screenWidth = 0, int screenHeight = 0)
        {
            Width = width;
            Height = height;
            ScreenWidth = screenWidth > 0 ? screenWidth : width;
            ScreenHeight = screenHeight > 0 ? screenHeight : height;
            DepthA = CreateColor(width, height, GraphicsFormat.R32_SFloat, true);
            DepthB = CreateColor(width, height, GraphicsFormat.R32_SFloat, true);
            Index = CreateColor(width, height, GraphicsFormat.R8_UNorm, false);
            Optical = CreateColor(width, height, GraphicsFormat.R16G16B16A16_SFloat, false);
            Colored = CreateColor(width, height, GraphicsFormat.R16G16B16A16_SFloat, false);
            Normals = CreateColor(width, height, GraphicsFormat.R16G16B16A16_SFloat, true);
            DepthBuffer = CreateDepth(width, height);
            Color = CreateColor(ScreenWidth, ScreenHeight, GraphicsFormat.R16G16B16A16_SFloat, false);
            Background = CreateColor(ScreenWidth, ScreenHeight, GraphicsFormat.R16G16B16A16_SFloat, false);
            CameraDepth = CreateDepth(ScreenWidth, ScreenHeight);
            SceneDepth = new Texture2D(ScreenWidth, ScreenHeight, GraphicsFormat.R32_SFloat, TextureCreationFlags.None)
            {
                filterMode = FilterMode.Point,
                wrapMode = TextureWrapMode.Clamp,
            };
            owned.Add(SceneDepth);
        }

        RenderTexture CreateColor(int width, int height, GraphicsFormat format, bool randomWrite)
        {
            var rt = new RenderTexture(width, height, format, GraphicsFormat.None)
            {
                enableRandomWrite = randomWrite,
                filterMode = format == GraphicsFormat.R16G16B16A16_SFloat && !randomWrite
                    ? FilterMode.Bilinear
                    : FilterMode.Point,
                wrapMode = TextureWrapMode.Clamp,
            };
            rt.Create();
            owned.Add(rt);
            return rt;
        }

        RenderTexture CreateDepth(int width, int height)
        {
            var rt = new RenderTexture(width, height, GraphicsFormat.None, GraphicsFormat.D32_SFloat);
            rt.Create();
            owned.Add(rt);
            return rt;
        }

        public FluidSurfaceTargets Targets => new()
        {
            cameraColor = Color,
            cameraDepth = CameraDepth,
            sceneDepth = SceneDepth,
            background = Background,
            depthA = DepthA,
            depthB = DepthB,
            index = Index,
            depthBuffer = DepthBuffer,
            optical = Optical,
            colored = Colored,
            normals = Normals,
            bufferWidth = Width,
            bufferHeight = Height,
        };

        public static FluidSurfaceCamera Perspective(int width, int height, float verticalFov, Matrix4x4 view) => new()
        {
            view = view,
            projection = Matrix4x4.Perspective(verticalFov, (float)width / height, Near, Far),
            near = Near,
            far = Far,
            orthographic = false,
            width = width,
            height = height,
        };

        public static FluidSurfaceCamera Orthographic(int width, int height, float halfHeight, Matrix4x4 view)
        {
            float halfWidth = halfHeight * width / height;
            return new FluidSurfaceCamera
            {
                view = view,
                projection = Matrix4x4.Ortho(-halfWidth, halfWidth, -halfHeight, halfHeight, Near, Far),
                near = Near,
                far = Far,
                orthographic = true,
                width = width,
                height = height,
            };
        }

        /// <summary>World to view of a camera at <paramref name="position"/> looking at <paramref name="target"/>, as
        /// Camera.worldToCameraMatrix (view space looks down -z).</summary>
        public static Matrix4x4 LookAt(Vector3 position, Vector3 target, Vector3 up)
        {
            Matrix4x4 cameraToWorld = Matrix4x4.TRS(position, Quaternion.LookRotation(target - position, up), Vector3.one);
            return Matrix4x4.Scale(new Vector3(1f, 1f, -1f)) * cameraToWorld.inverse;
        }

        /// <summary>The view ray through the centre of texel (x, y) of a width × height grid, in view space, with
        /// direction.z = -1 (the point at parameter t has eye depth t), as FluidViewRay.</summary>
        public static void Ray(in FluidSurfaceCamera camera, int width, int height, int x, int y, out D3 origin,
            out D3 direction)
        {
            Matrix4x4 p = camera.projection;
            double ndcX = 2.0 * (x + 0.5) / width - 1.0;
            double ndcY = 2.0 * (y + 0.5) / height - 1.0;
            if (camera.orthographic)
            {
                origin = new D3((ndcX - p.m03) / p.m00, (ndcY - p.m13) / p.m11, 0.0);
                direction = new D3(0.0, 0.0, -1.0);
            }
            else
            {
                origin = new D3(0.0, 0.0, 0.0);
                direction = new D3((ndcX + p.m02) / p.m00, (ndcY + p.m12) / p.m11, -1.0);
            }
        }

        /// <summary>Nearest intersection of a ray with the ellipsoid of centre c and orthogonal scaled axes a0..a2.</summary>
        public static bool IntersectEllipsoid(D3 origin, D3 direction, D3 c, D3 a0, D3 a1, D3 a2, out double tNear)
        {
            D3 offset = origin - c;
            var o = new D3(D3.Dot(a0, offset) / D3.Dot(a0, a0), D3.Dot(a1, offset) / D3.Dot(a1, a1),
                D3.Dot(a2, offset) / D3.Dot(a2, a2));
            var d = new D3(D3.Dot(a0, direction) / D3.Dot(a0, a0), D3.Dot(a1, direction) / D3.Dot(a1, a1),
                D3.Dot(a2, direction) / D3.Dot(a2, a2));
            double a = D3.Dot(d, d);
            double b = D3.Dot(o, d);
            double cc = D3.Dot(o, o) - 1.0;
            double disc = b * b - a * cc;
            tNear = 0.0;
            if (disc < 0.0)
                return false;
            tNear = (-b - Math.Sqrt(disc)) / a;
            return true;
        }

        /// <summary>Value of the camera's depth buffer at eye depth z, as FluidDeviceDepthFromEye; infinity for none.</summary>
        public static float DeviceDepth(in FluidSurfaceCamera camera, double eyeDepth)
        {
            bool reversed = SystemInfo.usesReversedZBuffer;
            if (double.IsInfinity(eyeDepth) || eyeDepth >= camera.far)
                return reversed ? 0f : 1f;
            if (camera.orthographic)
            {
                double linear = (eyeDepth - camera.near) / (camera.far - camera.near);
                return (float)(reversed ? 1.0 - linear : linear);
            }
            Vector4 z = FluidSurfacePipeline.ZBufferParams(camera.near, camera.far);
            return (float)((1.0 / eyeDepth - z.w) / z.z);
        }

        /// <summary>Fills the scene depth from an eye depth per screen texel (infinity for none).</summary>
        public void SetSceneDepth(in FluidSurfaceCamera camera, Func<int, int, double> eyeDepth = null)
        {
            var values = new float[ScreenWidth * ScreenHeight];
            for (int y = 0; y < ScreenHeight; y++)
            for (int x = 0; x < ScreenWidth; x++)
                values[y * ScreenWidth + x] = DeviceDepth(camera, eyeDepth?.Invoke(x, y) ?? double.PositiveInfinity);
            SceneDepth.SetPixelData(values, 0);
            SceneDepth.Apply(false, false);
        }

        /// <summary>Writes eye depths and renderer indices into <see cref="DepthA"/> and <see cref="Index"/>.</summary>
        public void UploadDepth(float[] depth, byte[] index)
        {
            var depthTexture = new Texture2D(Width, Height, GraphicsFormat.R32_SFloat, TextureCreationFlags.None);
            var indexTexture = new Texture2D(Width, Height, GraphicsFormat.R8_UNorm, TextureCreationFlags.None);
            try
            {
                depthTexture.SetPixelData(depth, 0);
                depthTexture.Apply(false, false);
                indexTexture.SetPixelData(index, 0);
                indexTexture.Apply(false, false);
                Graphics.CopyTexture(depthTexture, DepthA);
                Graphics.CopyTexture(indexTexture, Index);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(depthTexture);
                UnityEngine.Object.DestroyImmediate(indexTexture);
            }
        }

        public void Run(Action<CommandBuffer> record)
        {
            using var cmd = new CommandBuffer { name = "FluidRenderHarness" };
            record(cmd);
            Graphics.ExecuteCommandBuffer(cmd);
        }

        public RenderTexture Texture(RenderTargetIdentifier id) => id == new RenderTargetIdentifier(DepthA) ? DepthA :
            id == new RenderTargetIdentifier(DepthB) ? DepthB : throw new ArgumentException("not a depth target");

        public static float[] ReadFloats(RenderTexture rt)
        {
            AsyncGPUReadbackRequest request = AsyncGPUReadback.Request(rt);
            request.WaitForCompletion();
            Assert.That(request.hasError, Is.False, $"readback of {rt.name} failed");
            return request.GetData<float>().ToArray();
        }

        public static byte[] ReadBytes(RenderTexture rt)
        {
            AsyncGPUReadbackRequest request = AsyncGPUReadback.Request(rt);
            request.WaitForCompletion();
            Assert.That(request.hasError, Is.False, $"readback of {rt.name} failed");
            return request.GetData<byte>().ToArray();
        }

        public static Vector4[] ReadHalf4(RenderTexture rt)
        {
            AsyncGPUReadbackRequest request = AsyncGPUReadback.Request(rt);
            request.WaitForCompletion();
            Assert.That(request.hasError, Is.False, $"readback of {rt.name} failed");
            ushort[] raw = request.GetData<ushort>().ToArray();
            var result = new Vector4[raw.Length / 4];
            for (int i = 0; i < result.Length; i++)
            {
                result[i] = new Vector4(Mathf.HalfToFloat(raw[4 * i]), Mathf.HalfToFloat(raw[4 * i + 1]),
                    Mathf.HalfToFloat(raw[4 * i + 2]), Mathf.HalfToFloat(raw[4 * i + 3]));
            }
            return result;
        }

        public static ushort[] ReadRawHalf4(RenderTexture rt)
        {
            AsyncGPUReadbackRequest request = AsyncGPUReadback.Request(rt);
            request.WaitForCompletion();
            Assert.That(request.hasError, Is.False, $"readback of {rt.name} failed");
            return request.GetData<ushort>().ToArray();
        }

        public void Dispose()
        {
            Pipeline.Dispose();
            foreach (UnityEngine.Object o in owned)
            {
                if (o is RenderTexture rt)
                    rt.Release();
                UnityEngine.Object.DestroyImmediate(o);
            }
            owned.Clear();
        }
    }
}
