#include "../quad_geometry.hlsli"

cbuffer Camera : register(b0, space1) {
  float4 pixel_to_clip;
};

cbuffer PlanetComposite : register(b1, space1) {
  float4 bounds;
  float4 source_extent;
};

cbuffer Atmosphere : register(b0, space3) {
  float4 disc;
  float4 grid;
  float4 sun;
  float4 density;
  float4 rayleigh;
  float4 mie;
};

[[vk::combinedImageSampler]] Texture2D ground : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState ground_sampler : register(s0, space2);

float4 vertex(uint id : SV_VertexID) : SV_Position {
  return project_quad_vertex(id, bounds.xy, float4(bounds.z, 0, 0, bounds.w), pixel_to_clip);
}

float4 fragment(float4 position : SV_Position) : SV_Target0 {
  const float2 ray = (position.xy - disc.xy) * disc.z;
  const float ray_squared = dot(ray, ray);
  const float shell_squared = disc.w * disc.w;
  if (ray_squared >= shell_squared) return 0.0;

  const float2 texel = floor((position.xy - grid.xy) / sun.w);
  uint width, height;
  ground.GetDimensions(width, height);
  const float2 uv = (texel + 0.5) / float2(width, height);
  const float front = sqrt(shell_squared - ray_squared);
  const bool covered = ground.SampleLevel(ground_sampler, uv, 0).a > 0.5;
  // Only coverage is snapped to the texel grid. Solve depth along the display ray.
  const float closest = covered ? sqrt(max(0.0, 1.0 - ray_squared)) : 0.0;
  const float span = front - closest;

  const float pi = 3.14159265;
  const float rayleigh_phase = 3.0 / (16.0 * pi);
  // The map is viewed perpendicular to the orbital plane, so the scattering angle is 90 degrees.
  const float g_squared = density.z * density.z;
  const float mie_phase = (1.0 - g_squared) / (4.0 * pi * pow(1.0 + g_squared, 1.5));
  const float sun_side = dot(ray, sun.xy);
  const float shadow_width = 1.0 / density.x;
  // Concentrate samples near the ground or tangent point. Integrate z = span * u^3
  // with two Gauss points per interval, weighting each by dz/du.
  const int intervals = 8;
  const float offset = 0.5 / sqrt(3.0);
  float3 atmospheric_light = 0.0;
  float3 far_light = 0.0;
  float3 transmittance = 1.0;
  for (int i = 0; i < 2 * intervals; ++i) {
    const float u = 1.0 - (i / 2 + 0.5 + ((i & 1) ? offset : -offset)) / intervals;
    const float depth = closest + span * u * u * u;
    const float step_size = 3.0 * span * u * u / (2 * intervals);
    const float radius_squared = ray_squared + depth * depth;
    const float altitude = max(0.0, sqrt(radius_squared) - 1.0);
    const float2 optical_depth = exp(-altitude * density.xy) * step_size;
    const float3 rayleigh_depth = rayleigh.rgb * optical_depth.x;
    const float3 mie_depth = mie.rgb * optical_depth.y;
    const float sun_ray_clearance = sqrt(max(0.0, radius_squared - sun_side * sun_side)) - 1.0;
    const float daylight = sun_side >= 0.0 ? 1.0 : smoothstep(0.0, shadow_width, sun_ray_clearance);
    const float3 extinction = rayleigh_depth + mie_depth;
    const float3 step_transmittance = exp(-extinction);
    // Integrate attenuation across each sample, including optically thick paths on Gus.
    const float3 weight = (1.0 - step_transmittance) / max(extinction, 1e-4);
    const float3 scattered = daylight * lerp(1.0, weight, step(1e-4, extinction)) *
        (rayleigh_phase * rayleigh_depth + mie_phase * mie_depth);
    atmospheric_light += transmittance * scattered;
    // With the Sun in the map plane, the far half has identical samples in reverse order.
    far_light = scattered + step_transmittance * far_light;
    transmittance *= step_transmittance;
  }
  if (!covered) atmospheric_light += transmittance * far_light;
  // Surface diffuse lighting uses irradiance divided by pi as its sunlight unit.
  return float4(atmospheric_light * (pi * sun.z), 0.0);
}
