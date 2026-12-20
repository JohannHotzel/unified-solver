// Debug rendering of solver particles as lit spheres for URP. Drawn by UnifiedSolver.Rendering.ParticleRenderer
// with Graphics.RenderMeshPrimitives; positions come straight from the solver buffers.
Shader "UnifiedSolver/ParticleSpheres"
{
    Properties
    {
        _BaseColor("Color", Color) = (1, 1, 1, 1)
        _KinematicColor("Kinematic Color", Color) = (0.15, 0.15, 0.15, 1)
        _FluidColor("Fluid Color", Color) = (0.2, 0.5, 1, 1)
        _ParticleFilter("Particle Filter", Float) = 0
        [Toggle] _ColorByGroup("Color By Group", Float) = 1
    }

    SubShader
    {
        Tags { "RenderType" = "Opaque" "RenderPipeline" = "UniversalPipeline" "Queue" = "Geometry" }

        Pass
        {
            Name "ForwardLit"
            Tags { "LightMode" = "UniversalForward" }

            HLSLPROGRAM
            #pragma target 4.5
            #pragma vertex Vert
            #pragma fragment Frag
            #pragma multi_compile _ _MAIN_LIGHT_SHADOWS _MAIN_LIGHT_SHADOWS_CASCADE
            #pragma multi_compile_fragment _ _SHADOWS_SOFT _SHADOWS_SOFT_LOW _SHADOWS_SOFT_MEDIUM _SHADOWS_SOFT_HIGH

            #include "../../ParticleSpheres.hlsl"
            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Lighting.hlsl"

            struct Varyings
            {
                float4 positionCS : SV_POSITION;
                float3 positionWS : TEXCOORD0;
                float3 normalWS : TEXCOORD1;
                half3 color : TEXCOORD2;
            };

            Varyings Vert(Attributes input)
            {
                SphereVertex v = GetSphereVertex(input);
                Varyings o;
                o.positionCS = TransformWorldToHClip(v.positionWS);
                o.positionWS = v.positionWS;
                o.normalWS = v.normalWS;
                o.color = v.color;
                return o;
            }

            half4 Frag(Varyings i) : SV_Target
            {
                half3 n = normalize(i.normalWS);
                Light light = GetMainLight(TransformWorldToShadowCoord(i.positionWS));
                // Not light.distanceAttenuation: for the directional main light it is unity_LightData.z, a per-renderer
                // value that procedural draws do not get (it reads 0 and would remove all direct light).
                half shadow = light.shadowAttenuation;
                half nDotL = saturate(dot(n, light.direction));

                half3 viewDir = GetWorldSpaceNormalizeViewDir(i.positionWS);
                half3 halfDir = normalize(light.direction + viewDir);
                half specular = pow(saturate(dot(n, halfDir)), 48.0) * 0.25 * nDotL;

                half3 color = i.color * (SampleSH(n) + light.color * (nDotL * shadow))
                    + light.color * (specular * shadow);
                return half4(color, 1.0);
            }
            ENDHLSL
        }

        Pass
        {
            Name "ShadowCaster"
            Tags { "LightMode" = "ShadowCaster" }
            ColorMask 0

            HLSLPROGRAM
            #pragma target 4.5
            #pragma vertex Vert
            #pragma fragment Frag
            #pragma multi_compile_vertex _ _CASTING_PUNCTUAL_LIGHT_SHADOW

            #include "../../ParticleSpheres.hlsl"
            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Shadows.hlsl"

            // Set by URP for shadow caster passes (see URP ShadowCasterPass.hlsl).
            float3 _LightDirection;
            float3 _LightPosition;

            float4 Vert(Attributes input) : SV_POSITION
            {
                SphereVertex v = GetSphereVertex(input);
            #if defined(_CASTING_PUNCTUAL_LIGHT_SHADOW)
                float3 lightDirection = normalize(_LightPosition - v.positionWS);
            #else
                float3 lightDirection = _LightDirection;
            #endif
                float4 positionCS = TransformWorldToHClip(ApplyShadowBias(v.positionWS, v.normalWS, lightDirection));
                return ApplyShadowClamping(positionCS);
            }

            half4 Frag() : SV_Target
            {
                return 0;
            }
            ENDHLSL
        }

        Pass
        {
            Name "DepthOnly"
            Tags { "LightMode" = "DepthOnly" }
            ColorMask R

            HLSLPROGRAM
            #pragma target 4.5
            #pragma vertex Vert
            #pragma fragment Frag

            #include "../../ParticleSpheres.hlsl"

            float4 Vert(Attributes input) : SV_POSITION
            {
                return TransformWorldToHClip(GetSphereVertex(input).positionWS);
            }

            half Frag() : SV_Target
            {
                return 0;
            }
            ENDHLSL
        }

        Pass
        {
            Name "DepthNormals"
            Tags { "LightMode" = "DepthNormals" }

            HLSLPROGRAM
            #pragma target 4.5
            #pragma vertex Vert
            #pragma fragment Frag

            #include "../../ParticleSpheres.hlsl"

            struct Varyings
            {
                float4 positionCS : SV_POSITION;
                float3 normalWS : TEXCOORD0;
            };

            Varyings Vert(Attributes input)
            {
                SphereVertex v = GetSphereVertex(input);
                Varyings o;
                o.positionCS = TransformWorldToHClip(v.positionWS);
                o.normalWS = v.normalWS;
                return o;
            }

            half4 Frag(Varyings i) : SV_Target
            {
                return half4(NormalizeNormalPerPixel(i.normalWS), 0.0);
            }
            ENDHLSL
        }
    }
}
