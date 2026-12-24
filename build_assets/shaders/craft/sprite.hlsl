#include "../quad_geometry.hlsli"

// draw a unit quad in target-local pixels
cbuffer SpriteGeometry : register(b0, space1) {
  float2 origin_pixels;
  float4 xy_axis; // x-axis x/y, y-axis x/y
};

cbuffer Camera : register(b1, space1) {
  float4 pixel_to_clip;
};

[[vk::combinedImageSampler]] Texture2D albedo : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState albedo_sampler : register(s0, space2);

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
  float4 color = albedo.Sample(albedo_sampler, quad_uv_at_pixel(input.uv_transform, input.position.xy));
  if (color.a <= 0.0) discard;
  return color;
}
