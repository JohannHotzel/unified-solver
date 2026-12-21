#ifndef UNIFIED_SOLVER_FLUID_SURFACE_INCLUDED
#define UNIFIED_SOLVER_FLUID_SURFACE_INCLUDED

// Camera conventions shared by the screen-space fluid passes (FluidSurface.shader, FluidSmoothing.compute).
//
// All fluid buffers are render textures in Unity's texture convention: the texel centre uv (v up) lies at the
// unflipped normalised device coordinates 2 uv - 1 of the camera projection, on every graphics API. In a raster
// pass over such a target, uv = SV_Position.xy / size. Positions are in view space (camera at the origin, looking
// down -z); eye depth is the distance along the view axis, -z.

#define FLUID_MAX_RENDERERS 8

float4 _FluidProjParams;     // P00, P11, P02, P12 of the camera projection (not flipped for render textures)
float4 _FluidOrthoParams;    // P03, P13, 1 for an orthographic camera, 0 otherwise
float4 _FluidCameraParams;   // near, far, y sign of the raster projection (-1 when flipped), unused
float4 _FluidZBufferParams;  // as URP's _ZBufferParams, to read and write device depth
float4 _FluidBufferSize;     // width, height, 1 / width, 1 / height of the fluid buffers
float4 _FluidScreenSize;     // the same for the camera target

bool FluidIsOrthographic()
{
    return _FluidOrthoParams.z > 0.5;
}

// Ray through the texel centre uv in view space, with direction.z = -1: the point at parameter t has eye depth t.
void FluidViewRay(float2 uv, out float3 origin, out float3 direction)
{
    float2 ndc = uv * 2.0 - 1.0;
    if (FluidIsOrthographic())
    {
        origin = float3((ndc.x - _FluidOrthoParams.x) / _FluidProjParams.x,
            (ndc.y - _FluidOrthoParams.y) / _FluidProjParams.y, 0.0);
        direction = float3(0.0, 0.0, -1.0);
    }
    else
    {
        origin = 0.0;
        direction = float3((ndc.x + _FluidProjParams.z) / _FluidProjParams.x,
            (ndc.y + _FluidProjParams.w) / _FluidProjParams.y, -1.0);
    }
}

// View-space position of the surface at texel centre uv and eye depth z.
float3 FluidViewPosition(float2 uv, float eyeDepth)
{
    float3 origin, direction;
    FluidViewRay(uv, origin, direction);
    return origin + eyeDepth * direction;
}

// Eye depth from a value of the camera's depth buffer.
float FluidEyeDepthFromDevice(float rawDepth)
{
    if (FluidIsOrthographic())
    {
#if UNITY_REVERSED_Z
        rawDepth = 1.0 - rawDepth;
#endif
        return lerp(_FluidCameraParams.x, _FluidCameraParams.y, rawDepth);
    }
    return 1.0 / (_FluidZBufferParams.z * rawDepth + _FluidZBufferParams.w);
}

// Value of the camera's depth buffer at eye depth z.
float FluidDeviceDepthFromEye(float eyeDepth)
{
    if (FluidIsOrthographic())
    {
        float linear01 = (eyeDepth - _FluidCameraParams.x) / (_FluidCameraParams.y - _FluidCameraParams.x);
#if UNITY_REVERSED_Z
        return 1.0 - linear01;
#else
        return linear01;
#endif
    }
    return (1.0 / eyeDepth - _FluidZBufferParams.w) / _FluidZBufferParams.z;
}

// World size of one fluid-buffer texel at eye depth z (the smaller of its two sides).
float FluidTexelSize(float eyeDepth)
{
    float2 size = 2.0 * _FluidBufferSize.zw / _FluidProjParams.xy;
    return min(size.x, size.y) * (FluidIsOrthographic() ? 1.0 : eyeDepth);
}

#endif
