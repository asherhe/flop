#include "../quad_geometry.hlsli"
// geometry and uv conventions match the unlit sprite shader
// illumination arrives through the scene lighting texture, evaluated from
// scene normals in the lighting pass
cbuffer SpriteGeometry : register(b0, space1) {
  float2 origin_pixels;
  float4 xy_axis;
};

cbuffer Camera : register(b1, space1) {
  float4 pixel_to_clip;
};

[[vk::combinedImageSampler]] Texture2D albedo : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState albedo_sampler : register(s0, space2);
[[vk::combinedImageSampler]] Texture2D emission_map : register(t1, space2);
[[vk::combinedImageSampler]] SamplerState emission_map_sampler : register(s1, space2);
[[vk::combinedImageSampler]] Texture2D lighting : register(t2, space2);
[[vk::combinedImageSampler]] SamplerState lighting_sampler : register(s2, space2);

struct VertexOutput {
  float4 position : SV_Position;
  QuadUvTransform uv_transform;
};

VertexOutput vertex(uint id : SV_VertexID) {
  VertexOutput result;
  result.position = project_quad_vertex(id, origin_pixels, xy_axis, pixel_to_clip);
  result.position.z = 0.5;
  result.uv_transform = quad_uv_transform(origin_pixels, xy_axis);
  return result;
}

float4 fragment(VertexOutput input) : SV_Target0 {
  float2 uv = quad_uv_at_pixel(input.uv_transform, input.position.xy);
  float4 main = albedo.Sample(albedo_sampler, uv);
  uint light_width, light_height;
  lighting.GetDimensions(light_width, light_height);
  float3 shaded = main.rgb *
                  lighting.Sample(lighting_sampler, input.position.xy / float2(light_width, light_height)).rgb;
  float4 emission = emission_map.Sample(emission_map_sampler, uv);
  float alpha = emission.a + main.a * (1.0 - emission.a);
  if (alpha <= 0.0) discard;
  // Combine reflected light and emission in premultiplied linear RGB.
  float3 radiance = shaded * main.a + emission.rgb * emission.a;
  return float4(radiance / alpha, alpha);
}
