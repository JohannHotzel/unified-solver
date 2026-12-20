// Lit rendering of cloth, ropes and bodies for URP. Drawn by SolverCloth, SolverRope and SolverBody with
// Graphics.RenderPrimitivesIndexed; the vertices come from SolverMeshes.compute, or for bodies (SOLVER_BODY) from
// the rest mesh and the body transforms (see SolverMesh.hlsl).
// Cloth is drawn double sided: back faces flip the normal, so both sides are lit like the side facing the light.
Shader "UnifiedSolver/SolverMesh"
{
    Properties
    {
        _BaseMap("Texture", 2D) = "white" {}
        _BaseColor("Color", Color) = (1, 1, 1, 1)
        _Specular("Specular", Range(0, 1)) = 0.1
        [Enum(UnityEngine.Rendering.CullMode)] _Cull("Cull", Float) = 0
    }

    SubShader
    {
        Tags { "RenderType" = "Opaque" "RenderPipeline" = "UniversalPipeline" "Queue" = "Geometry" }
        Cull [_Cull]

        Pass
        {
            Name "ForwardLit"
            Tags { "LightMode" = "UniversalForward" }

            HLSLPROGRAM
            #pragma target 4.5
            #pragma vertex Vert
            #pragma fragment Frag
            #pragma multi_compile_local _ SOLVER_BODY
            #pragma multi_compile _ _MAIN_LIGHT_SHADOWS _MAIN_LIGHT_SHADOWS_CASCADE
            #pragma multi_compile_fragment _ _SHADOWS_SOFT _SHADOWS_SOFT_LOW _SHADOWS_SOFT_MEDIUM _SHADOWS_SOFT_HIGH

            #include "../../SolverMesh.hlsl"
            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Lighting.hlsl"

            struct Varyings
            {
                float4 positionCS : SV_POSITION;
                float3 positionWS : TEXCOORD0;
                float3 normalWS : TEXCOORD1;
                float2 uv : TEXCOORD2;
            };

            Varyings Vert(Attributes input)
            {
                SolverMeshVertex v = GetSolverMeshVertex(input);
                Varyings o;
                o.positionCS = TransformWorldToHClip(v.positionWS);
                o.positionWS = v.positionWS;
                o.normalWS = v.normalWS;
                o.uv = v.uv;
                return o;
            }

            half4 Frag(Varyings i, FRONT_FACE_TYPE face : FRONT_FACE_SEMANTIC) : SV_Target
            {
                half3 n = normalize(i.normalWS);
                n = IS_FRONT_VFACE(face, n, -n);
                half3 albedo = SAMPLE_TEXTURE2D(_BaseMap, sampler_BaseMap, i.uv).rgb * _BaseColor.rgb;

                Light light = GetMainLight(TransformWorldToShadowCoord(i.positionWS));
                // Not light.distanceAttenuation: for the directional main light it is unity_LightData.z, a per-renderer
                // value that procedural draws do not get (it reads 0 and would remove all direct light).
                half shadow = light.shadowAttenuation;
                half nDotL = saturate(dot(n, light.direction));

                half3 viewDir = GetWorldSpaceNormalizeViewDir(i.positionWS);
                half3 halfDir = normalize(light.direction + viewDir);
                half specular = pow(saturate(dot(n, halfDir)), 32.0) * _Specular * nDotL;

                half3 color = albedo * (SampleSH(n) + light.color * (nDotL * shadow))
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
            #pragma multi_compile_local _ SOLVER_BODY
            #pragma multi_compile_vertex _ _CASTING_PUNCTUAL_LIGHT_SHADOW

            #include "../../SolverMesh.hlsl"
            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Shadows.hlsl"

            // Set by URP for shadow caster passes (see URP ShadowCasterPass.hlsl).
            float3 _LightDirection;
            float3 _LightPosition;

            float4 Vert(Attributes input) : SV_POSITION
            {
                SolverMeshVertex v = GetSolverMeshVertex(input);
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
            #pragma multi_compile_local _ SOLVER_BODY

            #include "../../SolverMesh.hlsl"

            float4 Vert(Attributes input) : SV_POSITION
            {
                return TransformWorldToHClip(GetSolverMeshVertex(input).positionWS);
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
            #pragma multi_compile_local _ SOLVER_BODY

            #include "../../SolverMesh.hlsl"

            struct Varyings
            {
                float4 positionCS : SV_POSITION;
                float3 normalWS : TEXCOORD0;
            };

            Varyings Vert(Attributes input)
            {
                SolverMeshVertex v = GetSolverMeshVertex(input);
                Varyings o;
                o.positionCS = TransformWorldToHClip(v.positionWS);
                o.normalWS = v.normalWS;
                return o;
            }

            half4 Frag(Varyings i, FRONT_FACE_TYPE face : FRONT_FACE_SEMANTIC) : SV_Target
            {
                float3 n = IS_FRONT_VFACE(face, i.normalWS, -i.normalWS);
                return half4(NormalizeNormalPerPixel(n), 0.0);
            }
            ENDHLSL
        }
    }
}
