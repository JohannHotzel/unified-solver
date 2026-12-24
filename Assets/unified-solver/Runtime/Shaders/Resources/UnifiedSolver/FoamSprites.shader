// Spray, foam and bubbles as small soft discs that face the camera, stretched along their motion into streaks. Drawn by
// UnifiedSolver.Rendering.FoamPipeline with DrawProcedural, one quad of 6 vertices per entry of the ring, twice per frame:
// the bubbles before the liquid's surface, the rest after it. A sprite smaller than a pixel is drawn as large as one and
// fainter, so distant foam does not flicker.
Shader "Hidden/UnifiedSolver/FoamSprites"
{
    SubShader
    {
        Tags { "RenderPipeline" = "UniversalPipeline" }

        Pass
        {
            Name "FoamSprites"
            Cull Off
            ZWrite Off
            ZTest LEqual
            Blend One OneMinusSrcAlpha

            HLSLPROGRAM
            #pragma target 4.5
            #pragma vertex Vertex
            #pragma fragment Fragment
            #pragma multi_compile _ _MAIN_LIGHT_SHADOWS _MAIN_LIGHT_SHADOWS_CASCADE
            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"
            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Shadows.hlsl"

            // Particles deeper in the liquid than this are drawn before its surface.
            #define BELOW_SURFACE 0.5
            // Seconds over which a particle fades at the end of its life.
            #define FADE_TIME 0.4

            // Mirrors UnifiedSolver.FoamParticle.
            struct FoamParticle
            {
                float3 position;
                float timeLeft;
                float3 velocity;
                float depth;
            };

            StructuredBuffer<FoamParticle> _FoamParticles;
            float4x4 _SolverToWorld;
            float4x4 _WorldToView;
            float4x4 _FoamProjection;   // for the render target: GL.GetGPUProjectionMatrix(projection, true)
            float4 _FoamSprite;         // largest radius (world), opacity, exposure time, bias towards the camera (world)
            float4 _FoamColor;          // linear
            float4 _FoamLight;
            float4 _FoamAmbient;
            float4 _FoamView;           // size of a pixel at eye depth 1, near plane, 1 if orthographic
            float _FoamBelow;           // 1: only the bubbles inside the liquid, 0: only the others

            static const float2 Corners[6] =
                { float2(-1, -1), float2(1, -1), float2(-1, 1), float2(-1, 1), float2(1, -1), float2(1, 1) };

            struct Varyings
            {
                float4 positionCS : SV_POSITION;
                half2 corner : TEXCOORD0;
                nointerpolation half4 color : TEXCOORD1;
            };

            Varyings Vertex(uint vertexId : SV_VertexID, uint index : SV_InstanceID)
            {
                Varyings o;
                o.corner = 0.0;
                o.color = 0.0;
                o.positionCS = float4(2.0, 2.0, 2.0, 1.0);  // outside of the view
                FoamParticle p = _FoamParticles[index];
                if (!(p.timeLeft > 0.0) || (p.depth > BELOW_SURFACE) != (_FoamBelow > 0.5))
                    return o;
                float3 positionWS = mul(_SolverToWorld, float4(p.position, 1.0)).xyz;
                float3 center = mul(_WorldToView, float4(positionWS, 1.0)).xyz;
                if (-center.z <= _FoamView.y)
                    return o;

                // Half to full size, fixed per place in the ring.
                float radius = _FoamSprite.x * lerp(0.5, 1.0, frac(index * 0.61803399));
                float pixel = 0.75 * _FoamView.x * (_FoamView.z > 0.5 ? 1.0 : -center.z);
                float drawnRadius = max(radius, pixel);
                float2 motion = mul((float3x3)_WorldToView, mul((float3x3)_SolverToWorld, p.velocity)).xy;
                float halfStreak = 0.5 * _FoamSprite.z * length(motion);
                float2 along = halfStreak > 1e-6 ? normalize(motion) : float2(1.0, 0.0);
                float drawnLength = drawnRadius + halfStreak;
                float opacity = _FoamSprite.y * saturate(p.timeLeft / FADE_TIME) * (radius * radius)
                    / (drawnRadius * drawnLength);

                float2 corner = Corners[vertexId];
                center.xy += corner.x * drawnLength * along + corner.y * drawnRadius * float2(-along.y, along.x);
                // Foam lies in the surface: drawn slightly in front, it is not hidden by the bumps of the surface.
                if (_FoamBelow < 0.5)
                    center *= 1.0 - saturate(_FoamSprite.w / max(length(center), 1e-6)) * (1.0 - _FoamView.z);
                o.positionCS = mul(_FoamProjection, float4(center, 1.0));
                o.corner = corner;
                float shadow = MainLightRealtimeShadow(TransformWorldToShadowCoord(positionWS));
                o.color = half4(_FoamColor.rgb * (_FoamAmbient.rgb + shadow * _FoamLight.rgb), opacity);
                return o;
            }

            half4 Fragment(Varyings i) : SV_Target
            {
                half inside = 1.0 - dot(i.corner, i.corner);
                clip(inside);
                half alpha = saturate(i.color.a * min(2.0 * inside, 1.0));
                return half4(i.color.rgb * alpha, alpha);
            }
            ENDHLSL
        }
    }
}
