// Smoke sprites (Flex §7.2.4): every live diffuse particle as a camera-facing disc, drawn back to front in the order
// Smoke.compute sorted them, lit by the transmission it computed from the shadow map. The sprite grows and fades
// over the particle's lifetime, "to visually approximate diffusion of smoke density". Where it meets the scene it
// fades out over a soft distance (soft particles), so smoke cut by an object shows no hard line; behind the scene it
// is gone, which is its depth test. Drawn by UnifiedSolver.Rendering.SmokePipeline with DrawProcedural, one quad of
// 6 vertices per entry of the sorted list, into a buffer of half floats that the last pass lays over the camera
// target: blended straight into a camera target of 11-11-10 bit floats, the many faint layers at the edges of the
// smoke lost their blue (5 bits of mantissa) before their red and green, which tinted the edges yellow.
//
// Hundreds of sprites cover a pixel of dense smoke, so their fragment shader is kept short: the scene's eye depth comes
// from a texture of the buffer's size that the first pass (SmokeSceneDepth) computes once, and it calculates in half
// precision.
Shader "Hidden/UnifiedSolver/SmokeSprites"
{
    SubShader
    {
        Tags { "RenderPipeline" = "UniversalPipeline" }

        Pass
        {
            Name "SmokeSceneDepth"
            Cull Off
            ZWrite Off
            ZTest Always

            HLSLPROGRAM
            #pragma target 4.5
            #pragma vertex Vertex
            #pragma fragment Fragment
            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

            float4 _SmokeCamera;         // near, far, 1 if orthographic, unused
            float4 _SmokeZBufferParams;  // as URP's _ZBufferParams
            float4 _SmokeDepthScale;     // scene depth texels per buffer pixel (xy), last texel (zw)
            Texture2D<float> _SmokeSceneDepth;

            // Eye depth from a value of the camera's depth buffer.
            float EyeDepthFromDevice(float rawDepth)
            {
                if (_SmokeCamera.z > 0.5)
                {
#if UNITY_REVERSED_Z
                    rawDepth = 1.0 - rawDepth;
#endif
                    return lerp(_SmokeCamera.x, _SmokeCamera.y, rawDepth);
                }
                return 1.0 / (_SmokeZBufferParams.z * rawDepth + _SmokeZBufferParams.w);
            }

            // A triangle over the whole target.
            float4 Vertex(uint vertexId : SV_VertexID) : SV_POSITION
            {
                float2 corner = float2((vertexId << 1) & 2, vertexId & 2);
                return float4(corner * 2.0 - 1.0, 0.5, 1.0);
            }

            // The scene depth texel under this pixel: the buffer covers the camera's view in the same orientation, maybe
            // at a lower resolution.
            float Fragment(float4 positionCS : SV_POSITION) : SV_Target
            {
                int2 texel = min(int2(positionCS.xy * _SmokeDepthScale.xy), int2(_SmokeDepthScale.zw));
                return EyeDepthFromDevice(_SmokeSceneDepth.Load(int3(texel, 0)));
            }
            ENDHLSL
        }

        Pass
        {
            Name "SmokeSprites"
            Cull Off
            ZWrite Off
            ZTest Always
            // Premultiplied alpha, into a buffer that starts transparent.
            Blend One OneMinusSrcAlpha

            HLSLPROGRAM
            #pragma target 4.5
            #pragma vertex Vertex
            #pragma fragment Fragment
            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

            #define HIDDEN_KEY 0xffffffffu

            // Mirrors UnifiedSolver.DiffuseParticle.
            struct DiffuseParticle
            {
                float3 position;
                float age;
                float3 velocity;
                float lifetime;
            };

            StructuredBuffer<DiffuseParticle> _DiffuseParticles;
            StructuredBuffer<uint2> _SortPairs;       // key, index into the ring; back to front
            StructuredBuffer<float> _SmokeLight;      // transmission of the main light per ring entry
            float4x4 _SolverToWorld;
            float4x4 _WorldToView;
            float4x4 _SmokeProjection;   // for the render target: GL.GetGPUProjectionMatrix(projection, true)
            float4 _SmokeSprite;         // radius at birth (world), radius factor at the end of life, opacity at birth,
                                         // soft distance (world)
            float4 _SmokeColor;          // albedo, linear
            float4 _SmokeLightColor;     // main light, linear
            float4 _SmokeAmbient;        // linear
            Texture2D<float> _SmokeEyeDepth;  // of the scene, per pixel of the buffer (first pass)

            // Corner 0..3 of the quad of vertex 0..5 (two triangles).
            static const uint QuadCorners[6] = { 0, 1, 2, 2, 1, 3 };

            struct Varyings
            {
                float4 positionCS : SV_POSITION;
                half2 corner : TEXCOORD0;                  // -1..1 across the sprite
                nointerpolation half4 color : TEXCOORD1;   // lit colour, opacity
                nointerpolation float eyeDepth : TEXCOORD2;
            };

            Varyings Vertex(uint vertexId : SV_VertexID, uint instanceId : SV_InstanceID)
            {
                Varyings o;
                o.corner = 0.0;
                o.color = 0.0;
                o.eyeDepth = 0.0;
                // Hidden entries collapse to a point outside the view.
                o.positionCS = float4(2.0, 2.0, 2.0, 1.0);
                uint2 pair = _SortPairs[instanceId];
                if (pair.x == HIDDEN_KEY)
                    return o;

                DiffuseParticle p = _DiffuseParticles[pair.y];
                float age = saturate(p.age / max(p.lifetime, 1e-9));
                float radius = _SmokeSprite.x * lerp(1.0, _SmokeSprite.y, age);
                float3 center = mul(_WorldToView, mul(_SolverToWorld, float4(p.position, 1.0))).xyz;
                uint corner = QuadCorners[vertexId];
                float2 c = float2((corner & 1u) != 0 ? 1.0 : -1.0, (corner & 2u) != 0 ? 1.0 : -1.0);
                o.positionCS = mul(_SmokeProjection, float4(center + float3(c * radius, 0.0), 1.0));
                o.corner = c;
                float transmission = _SmokeLight[pair.y];
                o.color = float4(_SmokeColor.rgb * (_SmokeAmbient.rgb + transmission * _SmokeLightColor.rgb),
                    _SmokeSprite.z * (1.0 - age));
                o.eyeDepth = -center.z;
                return o;
            }

            half4 Fragment(Varyings i) : SV_Target
            {
                half falloff = saturate(1.0h - dot(i.corner, i.corner));
                falloff *= falloff;
                float scene = _SmokeEyeDepth.Load(int3(i.positionCS.xy, 0));
                half fade = saturate((scene - i.eyeDepth) / _SmokeSprite.w);
                half alpha = i.color.a * falloff * fade;
                return half4(i.color.rgb * alpha, alpha);
            }
            ENDHLSL
        }

        Pass
        {
            Name "SmokeComposite"
            Cull Off
            ZWrite Off
            ZTest Always
            Blend One OneMinusSrcAlpha

            HLSLPROGRAM
            #pragma target 4.5
            #pragma vertex Vertex
            #pragma fragment Fragment
            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

            Texture2D<float4> _SmokeAccumulation;
            float4 _SmokeTargetSize;     // width, height, 1 / width, 1 / height of the camera target

            // A triangle over the whole target.
            float4 Vertex(uint vertexId : SV_VertexID) : SV_POSITION
            {
                float2 corner = float2((vertexId << 1) & 2, vertexId & 2);
                return float4(corner * 2.0 - 1.0, 0.5, 1.0);
            }

            float4 Fragment(float4 positionCS : SV_POSITION) : SV_Target
            {
                return _SmokeAccumulation.SampleLevel(sampler_LinearClamp, positionCS.xy * _SmokeTargetSize.zw, 0.0);
            }
            ENDHLSL
        }
    }
}
