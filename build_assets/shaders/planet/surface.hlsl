#include "../quad_geometry.hlsli"

cbuffer PlanetSurface : register(b0, space3) {
  float4 disc; // normalized origin xy, normalized texel size, preview checker phase (-1 when off)
  float4 sun_direction;
  float4 surface_axes; // cosine and sine of the surface angle in the camera axes
};

[[vk::combinedImageSampler]] Texture2D albedo : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState albedo_sampler : register(s0, space2);
[[vk::combinedImageSampler]] Texture2D normal_map : register(t1, space2);
[[vk::combinedImageSampler]] SamplerState normal_sampler : register(s1, space2);
[[vk::combinedImageSampler]] Texture2D specular : register(t2, space2);
[[vk::combinedImageSampler]] SamplerState specular_sampler : register(s2, space2);
[[vk::combinedImageSampler]] Texture2D night_lights : register(t3, space2);
[[vk::combinedImageSampler]] SamplerState night_sampler : register(s3, space2);

float4 vertex(uint id : SV_VertexID) : SV_Position {
  return project_quad_vertex(id, float2(0, 0), float4(1, 0, 0, 1), float4(2, -2, -1, 1));
}

float2 rotate(float2 p, float cosine, float sine) {
  return float2(cosine * p.x - sine * p.y, sine * p.x + cosine * p.y);
}

float4 fragment(float4 position : SV_Position) : SV_Target0 {
  const float2 disc_position = disc.xy + position.xy * disc.z;
  const float radius_squared = dot(disc_position, disc_position);
  clip(1.0 - radius_squared);

  const float3 sphere =
      float3(disc_position.x, -disc_position.y, sqrt(max(0.0, 1.0 - radius_squared)));
  const float2 surface = rotate(sphere.xy, surface_axes.x, -surface_axes.y);
  if (disc.w >= 0.0) {
    // Mark every rendered texel, with broader bands fixed to the rotating surface.
    const float checker = fmod(floor(position.x) + floor(position.y) + disc.w, 2.0);
    const float band = step(0.0, sin(15.0 * surface.y + 5.0 * sin(4.0 * surface.x)));
    const float3 color = lerp(float3(0.06, 0.34, 0.68), float3(0.83, 0.45, 0.13), band);
    return float4(color * lerp(0.42, 1.0, checker), 1.0);
  }
  const float2 uv = float2(surface.x, -surface.y) * 0.5 + 0.5;
  const float3 body_normal = float3(surface, sphere.z);
  const float3 tangent = normalize(float3(max(body_normal.z, 0.0001), 0.0, -body_normal.x));
  const float3 bitangent = cross(body_normal, tangent);
  const float3 bump = normal_map.Sample(normal_sampler, uv).xyz * 2.0 - 1.0;
  const float3 perturbed = normalize(tangent * bump.x + bitangent * bump.y + body_normal * bump.z);
  const float3 normal = float3(rotate(perturbed.xy, surface_axes.x, surface_axes.y), perturbed.z);
  const float3 light = sun_direction.xyz;
  const float daylight = saturate(dot(normal, light));
  const float3 half_vector = normalize(light + float3(0, 0, 1));
  const float shine = pow(saturate(dot(normal, half_vector)), 20.0) * daylight;
  const float night = saturate((0.2 - dot(sphere, light)) * 4.0);
  const float3 base = albedo.Sample(albedo_sampler, uv).rgb;
  const float3 reflected = specular.Sample(specular_sampler, uv).rgb * shine;
  const float3 emission = night_lights.Sample(night_sampler, uv).rgb * night * 0.2;
  return float4(base * (float3(0.08, 0.1, 0.1) + daylight) + reflected + emission, 1.0);
}
