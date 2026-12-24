#include "../quad_geometry.hlsli"
cbuffer SpriteGeometry : register(b0, space1) {
  float2 origin_pixels;
  float4 xy_axis;
};

cbuffer Camera : register(b1, space1) {
  float4 pixel_to_clip;
};

cbuffer NormalGeometry : register(b2, space1) {
  float4 rotation;
};

[[vk::combinedImageSampler]] Texture2D albedo : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState albedo_sampler : register(s0, space2);
[[vk::combinedImageSampler]] Texture2D normal_map : register(t1, space2);
[[vk::combinedImageSampler]] SamplerState normal_map_sampler : register(s1, space2);

struct VertexOutput {
  float4 position : SV_Position;
  QuadUvTransform uv_transform;
  nointerpolation float2 rotation : TEXCOORD2;
};

VertexOutput vertex(uint id : SV_VertexID) {
  VertexOutput result;
  result.position = project_quad_vertex(id, origin_pixels, xy_axis, pixel_to_clip);
  result.uv_transform = quad_uv_transform(origin_pixels, xy_axis);
  result.rotation = rotation.xy;
  return result;
}

float4 fragment(VertexOutput input) : SV_Target0 {
  float2 uv = quad_uv_at_pixel(input.uv_transform, input.position.xy);
  float alpha = albedo.Sample(albedo_sampler, uv).a;
  float3 n = normalize(normal_map.Sample(normal_map_sampler, uv).xyz * 2.0 - 1.0);
  float c = input.rotation.x, s = input.rotation.y;
  n.xy = float2(c * n.x - s * n.y, s * n.x + c * n.y);
  return float4(n * 0.5 + 0.5, alpha);
}
