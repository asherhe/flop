#include "../quad_geometry.hlsli"

cbuffer Camera : register(b0, space1) {
  float4 pixel_to_clip;
};

cbuffer PlanetComposite : register(b1, space1) {
  float4 bounds;
  float4 source_extent;
};

[[vk::combinedImageSampler]] Texture2D planet_layer : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState planet_sampler : register(s0, space2);

struct VertexOutput {
  float4 position : SV_Position;
  float2 uv : TEXCOORD0;
};

VertexOutput vertex(uint id : SV_VertexID) {
  VertexOutput result;
  result.position = project_quad_vertex(
      id, bounds.xy, float4(bounds.z, 0, 0, bounds.w), pixel_to_clip
  );
  result.position.z = 0.5;
  result.uv = quad_vertex_pixels(id, float2(0, 0), float4(source_extent.x, 0, 0, source_extent.y));
  return result;
}

float4 fragment(VertexOutput input) : SV_Target0 {
  float4 color = planet_layer.Sample(planet_sampler, input.uv);
  if (color.a <= 0.0) discard;
  return color;
}
