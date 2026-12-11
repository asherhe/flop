#include "../quad_geometry.hlsli"

cbuffer Atmosphere : register(b0, space3) {
  float4 disc;
  float4 sun;
  float4 density;
  float4 rayleigh;
  float4 mie;
};

float4 vertex(uint id : SV_VertexID) : SV_Position {
  return project_quad_vertex(id, float2(0, 0), float4(1, 0, 0, 1), float4(2, -2, -1, 1));
}

float daylight(float radius_squared, float sun_projection, float shadow_width) {
  const float clearance = sqrt(max(0.0, radius_squared - sun_projection * sun_projection)) - 1.0;
  return sun_projection >= 0.0 ? 1.0 : smoothstep(0.0, shadow_width, clearance);
}

float3 scatter(float2 ray, float3 light_direction, float2 phase) {
  const float ray_squared = dot(ray, ray);
  const float shell_squared = disc.w * disc.w;
  if (ray_squared >= shell_squared) return 0.0;

  const float front = sqrt(shell_squared - ray_squared);
  const bool covered = ray_squared <= 1.0;
  const float closest = covered ? sqrt(max(0.0, 1.0 - ray_squared)) : 0.0;
  const float span = front - closest;

  const float sun_side = dot(float2(ray.x, -ray.y), light_direction.xy);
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
    const float3 extinction = rayleigh_depth + mie_depth;
    const float3 step_transmittance = exp(-extinction);
    // Integrate attenuation across each sample, including optically thick paths on Gus.
    const float3 weight = (1.0 - step_transmittance) / max(extinction, 1e-4);
    const float3 scattered = lerp(1.0, weight, step(1e-4, extinction)) *
        (phase.x * rayleigh_depth + phase.y * mie_depth);
    const float sun_depth = depth * light_direction.z;
    atmospheric_light += transmittance * scattered *
        daylight(radius_squared, sun_side + sun_depth, shadow_width);
    // The two halves share density and extinction. The Sun illuminates them differently.
    if (!covered) {
      far_light = scattered * daylight(radius_squared, sun_side - sun_depth, shadow_width) +
          step_transmittance * far_light;
    }
    transmittance *= step_transmittance;
  }
  if (!covered) atmospheric_light += transmittance * far_light;
  return atmospheric_light;
}

float4 fragment(float4 position : SV_Position) : SV_Target0 {
  const float2 center = disc.xy + position.xy * disc.z;
  const float3 light_direction = normalize(sun.xyz);
  const float cos_theta = light_direction.z; // The camera is on the +z side.
  const float g = density.z;
  const float pi = 3.14159265;
  const float2 phase = float2(
      3.0 * (1.0 + cos_theta * cos_theta) / (16.0 * pi),
      (1.0 - g * g) / (4.0 * pi * pow(1.0 + g * g - 2.0 * g * cos_theta, 1.5)));
  // Surface diffuse lighting uses irradiance divided by pi as its sunlight unit.
  const float irradiance = pi * sun.w;
  // Only the narrow band around the horizon needs multiple rays.
  if (abs(length(center) - 1.0) > 2.0 * disc.z)
    return float4(scatter(center, light_direction, phase) * irradiance, 0.0);

  // A rotated pattern samples four distinct rows and columns even at the poles.
  // Each ray stops at its own ground intersection. Surface coverage stays binary.
  const float2 a = float2(3, 1) * (disc.z / 8.0);
  const float2 b = float2(-a.y, a.x);
  const float3 light = scatter(center + a, light_direction, phase) +
      scatter(center - a, light_direction, phase) + scatter(center + b, light_direction, phase) +
      scatter(center - b, light_direction, phase);
  return float4(light * (0.25 * irradiance), 0.0);
}
