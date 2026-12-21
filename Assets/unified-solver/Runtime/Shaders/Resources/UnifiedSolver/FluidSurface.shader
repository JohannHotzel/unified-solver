// Screen-space fluid surface (van der Laan et al. 2009) with ellipsoid splatting (PBF §7, Yu & Turk 2010). Drawn by
// UnifiedSolver.Rendering.FluidSurfacePipeline:
//   pass 0 EllipsoidDepth: each fluid particle as its anisotropic ellipsoid, ray cast per pixel; the nearest eye depth
//          and the renderer index per pixel (§3.1). Unlike §3.1 without the scene's depth: the fluid buffers may have
//          a lower resolution, and the composite hides the fluid behind the scene at full resolution. Fluid cut off
//          at the scene in the buffers would leave partly covered texels along every object in front of it.
//   pass 1 Thickness: each particle's volume of fluid spread over a Gaussian kernel, added up along the ray (§3.3),
//          together with the absorption and colour of its fluid
//   pass 2 Composite: the smoothed surface shaded with Fresnel reflection, refraction through the absorbing fluid and
//          a specular highlight (§3.5), written into the camera target with its depth
// The smoothing between passes 1 and 2 is FluidSmoothing.compute.
Shader "Hidden/UnifiedSolver/FluidSurface"
{
    HLSLINCLUDE
    #pragma target 4.5
    #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"
    #include "../../FluidSurface.hlsl"

    #define PHASE_GROUP_MASK 0x000fffff
    #define PHASE_FLUID (1 << 21)
    #define PHASE_HIDDEN (1 << 22)
    #define PHASE_GAS (1 << 23)
    #define FLUID_MAX_APPEARANCES 8

    float4x4 _FluidProjMatrix;   // camera projection, not flipped
    Texture2D<float> _FluidSceneDepth;

    // Per draw (one renderer).
    StructuredBuffer<float4> _Ellipsoids;  // 4 per slot: centre (w 1 if drawn), three axes scaled by their radii
    StructuredBuffer<float4> _Positions;
    StructuredBuffer<int> _Phases;
    StructuredBuffer<uint> _ActiveSlots;
    float4x4 _SolverToView;
    float _RendererIndex;
    float _ThicknessSigma;                // standard deviation of a particle's Gaussian of fluid, in solver units
    float _ThicknessVolume;               // fluid volume per particle, (2r)^3, in solver units
    float4 _DefaultAbsorption;            // rgb: absorption per metre
    float4 _DefaultFluidColor;            // rgb: colour of thick fluid
    float _AppearanceCount;
    float4 _AppearanceGroups[FLUID_MAX_APPEARANCES];      // x: particle group
    float4 _AppearanceAbsorption[FLUID_MAX_APPEARANCES];
    float4 _AppearanceFluidColor[FLUID_MAX_APPEARANCES];

    // Corner 0..3 of the quad of vertex 0..5 (two triangles).
    static const uint QuadCorners[6] = { 0, 1, 2, 2, 1, 3 };

    // Screen-space bounding box (unflipped NDC: min.xy, max.xy) of the ellipsoid with view-space centre c and
    // view-space axes a0, a1, a2 scaled by their radii, from the tangent planes of its dual quadric (Sigg et al. 2006,
    // "GPU-Based Ray-Casting of Quadratic Surfaces"): with T = P [a0 a1 a2 c] and D = diag(1, 1, 1, -1), the plane
    // x = X w touches it where (r0 - X r3)^T D (r0 - X r3) = 0, r_i the rows of T. False when the ellipsoid crosses
    // the plane of the camera or lies outside the view.
    bool EllipsoidBounds(float3 c, float3 a0, float3 a1, float3 a2, out float4 bounds)
    {
        float4 r0 = float4(dot(_FluidProjMatrix[0].xyz, a0), dot(_FluidProjMatrix[0].xyz, a1),
            dot(_FluidProjMatrix[0].xyz, a2), dot(_FluidProjMatrix[0], float4(c, 1.0)));
        float4 r1 = float4(dot(_FluidProjMatrix[1].xyz, a0), dot(_FluidProjMatrix[1].xyz, a1),
            dot(_FluidProjMatrix[1].xyz, a2), dot(_FluidProjMatrix[1], float4(c, 1.0)));
        float4 r3 = float4(dot(_FluidProjMatrix[3].xyz, a0), dot(_FluidProjMatrix[3].xyz, a1),
            dot(_FluidProjMatrix[3].xyz, a2), dot(_FluidProjMatrix[3], float4(c, 1.0)));
        float s00 = dot(r0.xyz, r0.xyz) - r0.w * r0.w;
        float s03 = dot(r0.xyz, r3.xyz) - r0.w * r3.w;
        float s11 = dot(r1.xyz, r1.xyz) - r1.w * r1.w;
        float s13 = dot(r1.xyz, r3.xyz) - r1.w * r3.w;
        float s33 = dot(r3.xyz, r3.xyz) - r3.w * r3.w;
        float discX = s03 * s03 - s00 * s33;
        float discY = s13 * s13 - s11 * s33;
        bounds = 0.0;
        // s33 < 0: the ellipsoid lies entirely on one side of the camera plane; r3.w < 0: in front of it.
        if (!(s33 < 0.0) || discX < 0.0 || discY < 0.0 || r3.w <= 0.0)
            return false;
        float2 rootsX = (s03 + float2(-1.0, 1.0) * sqrt(discX)) / s33;
        float2 rootsY = (s13 + float2(-1.0, 1.0) * sqrt(discY)) / s33;
        bounds = float4(min(rootsX.x, rootsX.y), min(rootsY.x, rootsY.y), max(rootsX.x, rootsX.y),
            max(rootsY.x, rootsY.y));
        return all(bounds.xy < 1.0) && all(bounds.zw > -1.0);
    }

    // Raster position of corner (0..3) of the box: unflipped NDC, mirrored in y when the target's projection is.
    float4 BoxCorner(float4 bounds, uint corner)
    {
        float x = (corner & 1) != 0 ? bounds.z : bounds.x;
        float y = (corner & 2) != 0 ? bounds.w : bounds.y;
        return float4(clamp(x, -1.0, 1.0), clamp(y, -1.0, 1.0) * _FluidCameraParams.z, 0.5, 1.0);
    }

    // Inverse of the axis matrix [a0 a1 a2] (orthogonal columns): its rows are a_k / |a_k|^2.
    float3 InverseRow(float3 a)
    {
        return a / max(dot(a, a), 1e-20);
    }

    // Nearest and farthest ray parameters of the unit sphere in the ellipsoid's frame, or false if the ray misses.
    bool IntersectUnitSphere(float3 originUnit, float3 directionUnit, out float tNear, out float tFar)
    {
        float a = dot(directionUnit, directionUnit);
        float b = dot(originUnit, directionUnit);
        float c = dot(originUnit, originUnit) - 1.0;
        float disc = b * b - a * c;
        tNear = 0.0;
        tFar = 0.0;
        if (disc < 0.0)
            return false;
        float s = sqrt(disc);
        tNear = (-b - s) / a;
        tFar = (-b + s) / a;
        return true;
    }

    float SceneEyeDepth(float2 uv)
    {
        int2 texel = min(int2(uv * _FluidScreenSize.xy), int2(_FluidScreenSize.xy) - 1);
        return FluidEyeDepthFromDevice(_FluidSceneDepth.Load(int3(texel, 0)));
    }
    ENDHLSL

    SubShader
    {
        Tags { "RenderPipeline" = "UniversalPipeline" }
        Cull Off

        Pass
        {
            Name "EllipsoidDepth"
            ZTest LEqual
            ZWrite On
            Blend Off

            HLSLPROGRAM
            #pragma vertex Vert
            #pragma fragment Frag

            struct Varyings
            {
                float4 positionCS : SV_POSITION;
                nointerpolation float3 center : TEXCOORD0;
                nointerpolation float3 inverse0 : TEXCOORD1;
                nointerpolation float3 inverse1 : TEXCOORD2;
                nointerpolation float3 inverse2 : TEXCOORD3;
            };

            Varyings Vert(uint vertexID : SV_VertexID, uint instanceID : SV_InstanceID)
            {
                Varyings o = (Varyings)0;
                uint slot = _ActiveSlots[instanceID];
                float4 center = _Ellipsoids[slot * 4];
                o.positionCS = float4(0.0, 0.0, 0.0, 1.0);
                if (center.w < 0.5)
                    return o;

                float3 c = mul(_SolverToView, float4(center.xyz, 1.0)).xyz;
                float3 a0 = mul((float3x3)_SolverToView, _Ellipsoids[slot * 4 + 1].xyz);
                float3 a1 = mul((float3x3)_SolverToView, _Ellipsoids[slot * 4 + 2].xyz);
                float3 a2 = mul((float3x3)_SolverToView, _Ellipsoids[slot * 4 + 3].xyz);
                float4 bounds;
                if (!EllipsoidBounds(c, a0, a1, a2, bounds))
                    return o;

                o.positionCS = BoxCorner(bounds, QuadCorners[vertexID]);
                o.center = c;
                o.inverse0 = InverseRow(a0);
                o.inverse1 = InverseRow(a1);
                o.inverse2 = InverseRow(a2);
                return o;
            }

            void Frag(Varyings i, out float eyeDepth : SV_Target0, out float rendererIndex : SV_Target1,
                out float depth : SV_Depth)
            {
                float2 uv = i.positionCS.xy * _FluidBufferSize.zw;
                float3 origin, direction;
                FluidViewRay(uv, origin, direction);
                float3 offset = origin - i.center;
                float3 originUnit = float3(dot(i.inverse0, offset), dot(i.inverse1, offset), dot(i.inverse2, offset));
                float3 directionUnit = float3(dot(i.inverse0, direction), dot(i.inverse1, direction),
                    dot(i.inverse2, direction));
                float tNear, tFar;
                if (!IntersectUnitSphere(originUnit, directionUnit, tNear, tFar) || tNear <= _FluidCameraParams.x)
                    discard;

                eyeDepth = tNear;
                rendererIndex = _RendererIndex / 255.0;
                float linear01 = saturate(tNear / _FluidCameraParams.y);
            #if UNITY_REVERSED_Z
                depth = 1.0 - linear01;
            #else
                depth = linear01;
            #endif
            }
            ENDHLSL
        }

        Pass
        {
            Name "Thickness"
            ZTest Always
            ZWrite Off
            Blend One One

            HLSLPROGRAM
            #pragma vertex Vert
            #pragma fragment Frag

            // The kernel is cut off at 3 sigma and lowered by its value there, so it ends at zero.
            #define KERNEL_CUTOFF 3.0
            #define KERNEL_FLOOR 0.011108996538242306     // exp(-KERNEL_CUTOFF^2 / 2)
            #define KERNEL_MASS 5.899285946133325         // integral of exp(-s^2/2) - KERNEL_FLOOR over s <= 3

            struct Varyings
            {
                float4 positionCS : SV_POSITION;
                nointerpolation float3 center : TEXCOORD0;
                nointerpolation float2 kernel : TEXCOORD1;   // x: 1 / sigma, y: volume / (KERNEL_MASS sigma^2)
                nointerpolation float3 absorption : TEXCOORD2;
                nointerpolation float3 fluidColor : TEXCOORD3;
            };

            void Appearance(int phase, out float3 absorption, out float3 fluidColor)
            {
                absorption = _DefaultAbsorption.rgb;
                fluidColor = _DefaultFluidColor.rgb;
                int group = phase & PHASE_GROUP_MASK;
                for (int k = 0; k < (int)_AppearanceCount; k++)
                {
                    if ((int)_AppearanceGroups[k].x == group)
                    {
                        absorption = _AppearanceAbsorption[k].rgb;
                        fluidColor = _AppearanceFluidColor[k].rgb;
                    }
                }
            }

            // Standard normal distribution function, with erf after Winitzki (2008): error below 1.3e-4.
            float NormalCdf(float x)
            {
                float u = clamp(x, -8.0, 8.0) * 0.70710678;
                float u2 = u * u;
                float erf = sqrt(1.0 - exp(-u2 * (1.2732395 + 0.147 * u2) / (1.0 + 0.147 * u2)));
                return 0.5 + 0.5 * (u < 0.0 ? -erf : erf);
            }

            Varyings Vert(uint vertexID : SV_VertexID, uint instanceID : SV_InstanceID)
            {
                Varyings o = (Varyings)0;
                uint slot = _ActiveSlots[instanceID];
                int phase = _Phases[slot];
                o.positionCS = float4(0.0, 0.0, 0.0, 1.0);
                if ((phase & PHASE_FLUID) == 0 || (phase & (PHASE_HIDDEN | PHASE_GAS)) != 0)
                    return o;

                float3 c = mul(_SolverToView, float4(_Positions[slot].xyz, 1.0)).xyz;
                // A uniformly scaled solver transform scales the kernel and the volume along.
                float scale = length(_SolverToView[0].xyz);
                float sigma = _ThicknessSigma * scale;
                float reach = KERNEL_CUTOFF * sigma;
                float4 bounds;
                if (!EllipsoidBounds(c, float3(reach, 0.0, 0.0), float3(0.0, reach, 0.0), float3(0.0, 0.0, reach),
                    bounds))
                    return o;

                o.positionCS = BoxCorner(bounds, QuadCorners[vertexID]);
                o.center = c;
                o.kernel = float2(1.0 / sigma, _ThicknessVolume * scale * scale * scale / (KERNEL_MASS * sigma * sigma));
                Appearance(phase, o.absorption, o.fluidColor);
                return o;
            }

            // The particle is a Gaussian blob of fluid with its volume: along the ray it adds the line integral of
            // the blob, a 2D Gaussian of the ray's distance from the centre, times the part of the blob that lies
            // between the near plane and the scene. On a lattice of spacing 2r with sigma = r the sum varies by 3 %.
            void Frag(Varyings i, out float4 optical : SV_Target0, out float4 colored : SV_Target1)
            {
                float2 uv = i.positionCS.xy * _FluidBufferSize.zw;
                float3 origin, direction;
                FluidViewRay(uv, origin, direction);
                float3 offset = i.center - origin;
                float lengthSq = dot(direction, direction);
                float tClosest = dot(offset, direction) / lengthSq;   // eye depth of the ray's point nearest the centre
                float distanceSq = max(dot(offset, offset) - tClosest * tClosest * lengthSq, 0.0);
                float profile = exp(-0.5 * distanceSq * i.kernel.x * i.kernel.x) - KERNEL_FLOOR;
                if (profile <= 0.0)
                    discard;
                float alongRay = sqrt(lengthSq) * i.kernel.x;          // eye depth to standard deviations
                float inside = NormalCdf((SceneEyeDepth(uv) - tClosest) * alongRay)
                    - NormalCdf((_FluidCameraParams.x - tClosest) * alongRay);
                float thickness = i.kernel.y * profile * inside;
                if (thickness <= 0.0)
                    discard;

                float meanAbsorption = dot(i.absorption, 1.0 / 3.0);
                optical = float4(i.absorption * thickness, thickness);
                colored = float4(i.fluidColor * (meanAbsorption * thickness), meanAbsorption * thickness);
            }
            ENDHLSL
        }

        Pass
        {
            Name "Composite"
            ZTest LEqual
            ZWrite On
            Blend SrcAlpha OneMinusSrcAlpha

            HLSLPROGRAM
            #pragma vertex Vert
            #pragma fragment Frag
            #include "Packages/com.unity.render-pipelines.core/ShaderLibrary/EntityLighting.hlsl"

            Texture2D<float> _FluidDepth;      // smoothed eye depth (fluid buffer)
            Texture2D<float> _FluidIndex;      // renderer index / 255
            Texture2D<float4> _FluidNormals;   // view-space normals
            Texture2D<float4> _FluidOptical;   // rgb: absorption x length, a: length (thickness)
            Texture2D<float4> _FluidColored;   // rgb: colour x mean absorption x length, a: mean absorption x length
            Texture2D<float4> _FluidBackground;

            float4x4 _FluidInvViewMatrix;
            float4 _FluidLightDirection;       // towards the light, world space
            float4 _FluidLightColor;
            float4 _FluidAmbientSky;
            float4 _FluidAmbientGround;
            // Per renderer: x Fresnel reflectance at normal incidence, y refraction, z specular, w shininess.
            float4 _FluidShading[FLUID_MAX_RENDERERS];
            // Per renderer: x discontinuity threshold (m), y maximum thickness for refraction (m), z debug view
            // (FluidSurfaceDebugView: 0 none, 1 normals, 2 thickness, 3 diffuse).
            float4 _FluidCompositeParams[FLUID_MAX_RENDERERS];

            struct Varyings
            {
                float4 positionCS : SV_POSITION;
            };

            Varyings Vert(uint vertexID : SV_VertexID)
            {
                // Full-screen triangle.
                Varyings o;
                float2 corner = float2((vertexID << 1) & 2, vertexID & 2);
                o.positionCS = float4(corner * 2.0 - 1.0, 0.5, 1.0);
                return o;
            }

            uint IndexAt(int2 texel)
            {
                return (uint)round(_FluidIndex.Load(int3(texel, 0)) * 255.0);
            }

            void Frag(Varyings i, out half4 color : SV_Target, out float depth : SV_Depth)
            {
                float2 uv = i.positionCS.xy * _FluidScreenSize.zw;

                // The fluid buffers may have a lower resolution: blend the 2x2 texels around uv that belong to the
                // front surface, by their bilinear weights. The weight of all texels with fluid, of any surface, is
                // the coverage, which softens the silhouettes against the scene; where the front surface ends in
                // front of another, the pixel stays covered.
                float2 p = uv * _FluidBufferSize.xy - 0.5;
                int2 base = int2(floor(p));
                float2 f = p - base;
                int2 maxTexel = int2(_FluidBufferSize.xy) - 1;
                float zs[4];
                float ws[4];
                int2 texels[4];
                float front = 1e30;
                uint frontIndex = 0;
                float coverage = 0.0;
                [unroll]
                for (int k = 0; k < 4; k++)
                {
                    int2 offset = int2(k & 1, k >> 1);
                    texels[k] = clamp(base + offset, 0, maxTexel);
                    zs[k] = _FluidDepth.Load(int3(texels[k], 0));
                    ws[k] = (offset.x == 1 ? f.x : 1.0 - f.x) * (offset.y == 1 ? f.y : 1.0 - f.y);
                    if (zs[k] > 0.0 && ws[k] > 0.0)
                    {
                        coverage += ws[k];
                        if (zs[k] < front)
                        {
                            front = zs[k];
                            frontIndex = IndexAt(texels[k]);
                        }
                    }
                }
                if (coverage <= 1e-4)
                    discard;

                float threshold = _FluidCompositeParams[frontIndex].x;
                float frontWeight = 0.0;
                float z = 0.0;
                float3 normal = 0.0;
                [unroll]
                for (int m = 0; m < 4; m++)
                {
                    bool include = zs[m] > 0.0 && zs[m] - front <= threshold && IndexAt(texels[m]) == frontIndex;
                    float w = include ? ws[m] : 0.0;
                    frontWeight += w;
                    z += w * zs[m];
                    normal += w * _FluidNormals.Load(int3(texels[m], 0)).xyz;
                }
                z /= frontWeight;
                if (z >= SceneEyeDepth(uv))
                    discard;

                float3 positionVS = FluidViewPosition(uv, z);
                float3 viewDirVS = FluidIsOrthographic() ? float3(0.0, 0.0, 1.0) : normalize(-positionVS);
                float3 normalVS = normalize(normal);
                float3 normalWS = normalize(mul((float3x3)_FluidInvViewMatrix, normalVS));
                float3 viewDirWS = normalize(mul((float3x3)_FluidInvViewMatrix, viewDirVS));
                float4 shading = _FluidShading[frontIndex];

                // Fresnel (Schlick) for the reflected part of Eq. 13.
                float nDotV = saturate(dot(normalVS, viewDirVS));
                float fresnel = shading.x + (1.0 - shading.x) * pow(1.0 - nDotV, 5.0);

                // Eq. 14: the background seen through the fluid, absorbed per colour channel by its thickness
                // (Beer-Lambert), and the colour of the fluid itself where it is thick.
                float4 optical = _FluidOptical.SampleLevel(sampler_LinearClamp, uv, 0);
                float4 colored = _FluidColored.SampleLevel(sampler_LinearClamp, uv, 0);
                float3 transmittance = exp(-optical.rgb);
                float3 fluidColor = colored.a > 1e-6 ? colored.rgb / colored.a : 0.0;
                float3 ambient = lerp(_FluidAmbientGround.rgb, _FluidAmbientSky.rgb, normalWS.y * 0.5 + 0.5);
                float3 litFluid = fluidColor * (ambient
                    + _FluidLightColor.rgb * saturate(dot(normalWS, _FluidLightDirection.xyz)));

                // Refraction (Eq. 15): the background is displaced along the normal in proportion to the thickness,
                // here as a world-space displacement projected at the surface's depth. Where the displaced point lies
                // in front of the fluid, the undisplaced one is used, so objects in front never show through.
                float thickness = min(optical.a, _FluidCompositeParams[frontIndex].y);
                float2 displacement = normalVS.xy * (shading.y * thickness);
                float2 uvPerMetre = 0.5 * _FluidProjParams.xy / (FluidIsOrthographic() ? 1.0 : z);
                float2 refractedUV = saturate(uv + displacement * uvPerMetre);
                if (SceneEyeDepth(refractedUV) < z)
                    refractedUV = uv;
                float3 background = _FluidBackground.SampleLevel(sampler_LinearClamp, refractedUV, 0).rgb;
                float3 refracted = lerp(litFluid, background, transmittance);

                // Reflection of the environment and the highlight of the main light.
                float3 reflectDir = reflect(-viewDirWS, normalWS);
                float3 reflected = DecodeHDREnvironment(SAMPLE_TEXTURECUBE_LOD(_GlossyEnvironmentCubeMap,
                    sampler_GlossyEnvironmentCubeMap, reflectDir, 0), _GlossyEnvironmentCubeMap_HDR);
                float3 halfDir = normalize(_FluidLightDirection.xyz + viewDirWS);
                float specular = shading.z * pow(saturate(dot(normalWS, halfDir)), shading.w);

                float3 result = refracted * (1.0 - fresnel) + reflected * fresnel + _FluidLightColor.rgb * specular;
                int debugView = (int)_FluidCompositeParams[frontIndex].z;
                if (debugView == 1)
                    result = normalWS * 0.5 + 0.5;
                else if (debugView == 2)
                    result = saturate(optical.a);
                else if (debugView == 3)
                    result = 0.08 + 0.8 * saturate(dot(normalWS, _FluidLightDirection.xyz));
                color = half4(result, saturate(coverage));
                depth = FluidDeviceDepthFromEye(z);
            }
            ENDHLSL
        }
    }
}
