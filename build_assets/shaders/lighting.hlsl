#include "fullscreen_triangle.hlsli"

[[vk::combinedImageSampler]] Texture2D normal_texture : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState normal_sampler : register(s0, space2);
[[vk::combinedImageSampler]] Texture2D sun_direction_spread : register(t1, space2);
[[vk::combinedImageSampler]] SamplerState sun_direction_sampler : register(s1, space2);
[[vk::combinedImageSampler]] Texture2D sun_color : register(t2, space2);
[[vk::combinedImageSampler]] SamplerState sun_color_sampler : register(s2, space2);
[[vk::combinedImageSampler]] Texture2D shine_direction_spread : register(t3, space2);
[[vk::combinedImageSampler]] SamplerState shine_direction_sampler : register(s3, space2);
[[vk::combinedImageSampler]] Texture2D shine_color : register(t4, space2);
[[vk::combinedImageSampler]] SamplerState shine_color_sampler : register(s4, space2);

float3 response(float3 normal, float4 direction_spread, float4 color) {
  float3 direction = direction_spread.xyz;
  if (dot(direction, direction) <= 1e-12) return 0.0;
  direction = normalize(direction);
  float spread = saturate(direction_spread.w);
  return color.rgb * color.a * saturate(spread + (1.0 - spread) * dot(normal, direction));
}

float4 fragment(FullscreenVertex input) : SV_Target0 {
  float3 normal = normal_texture.Sample(normal_sampler, input.uv).xyz * 2.0 - 1.0;
  normal = dot(normal, normal) > 1e-12 ? normalize(normal) : float3(0, 0, 1);
  float3 light = response(normal, sun_direction_spread.Sample(sun_direction_sampler, input.uv),
                          sun_color.Sample(sun_color_sampler, input.uv));
  light += response(normal, shine_direction_spread.Sample(shine_direction_sampler, input.uv),
                    shine_color.Sample(shine_color_sampler, input.uv));
  return float4(light, 0.0);
}
