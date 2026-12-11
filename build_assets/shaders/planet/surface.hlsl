#include "../quad_geometry.hlsli"

cbuffer PlanetSurface : register(b0, space3) {
  float4 disc; // normalized origin xy, normalized texel size and atmosphere radius
  float4 sun_direction; // xyz: unit direction, w: intensity
  float albedo_gain;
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
[[vk::combinedImageSampler]] Texture2D sun_transmittance_lut : register(t4, space2);
[[vk::combinedImageSampler]] SamplerState sun_transmittance_sampler : register(s4, space2);

#include "sun_transmittance.hlsli"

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
  const float2 uv = float2(surface.x, -surface.y) * 0.5 + 0.5;
  const float3 body_normal = float3(surface, sphere.z);
  const float3 tangent = normalize(float3(max(body_normal.z, 0.0001), 0.0, -body_normal.x));
  const float3 bitangent = cross(body_normal, tangent);
  const float3 bump = normal_map.Sample(normal_sampler, uv).xyz * 2.0 - 1.0;
  const float3 perturbed = normalize(tangent * bump.x + bitangent * bump.y + body_normal * bump.z);
  const float3 normal = float3(rotate(perturbed.xy, surface_axes.x, surface_axes.y), perturbed.z);
  const float3 light = normalize(sun_direction.xyz);
  const float daylight = saturate(dot(normal, light));
  const float3 half_vector = normalize(light + float3(0, 0, 1));
  const float shine = pow(saturate(dot(normal, half_vector)), 20.0) * daylight;
  const float solar_projection = dot(sphere, light);
  const float night = saturate((0.2 - solar_projection) * 4.0);
  float3 direct_sun = 1.0;
  [branch] if (disc.w > 1.0 && daylight > 0.0) {
    uint sun_width, sun_height;
    sun_transmittance_lut.GetDimensions(sun_width, sun_height);
    direct_sun = sunlight_transmittance(
        1.0, solar_projection, disc.w, sqrt(disc.w * disc.w - 1.0), float2(sun_width, sun_height)
    );
  }
  const float3 base = albedo.Sample(albedo_sampler, uv).rgb * albedo_gain;
  const float3 reflected = specular.Sample(specular_sampler, uv).rgb * shine;
  const float3 emission = night_lights.Sample(night_sampler, uv).rgb * night * 0.2;
  const float3 surface_light =
      base * (float3(0.008, 0.009, 0.01) + daylight * direct_sun) + reflected * direct_sun;
  return float4(surface_light * sun_direction.w + emission, 1.0);
}
