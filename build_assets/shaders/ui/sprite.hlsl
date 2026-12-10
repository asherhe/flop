#include "../quad_geometry.hlsli"

cbuffer Camera : register(b0, space1) {
  float4 pixel_to_clip;
};

cbuffer UiSprite : register(b1, space1) {
  float4 bounds;
  float4 uv_rect;
  float4 tint;
};

[[vk::combinedImageSampler]] Texture2D atlas : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState atlas_sampler : register(s0, space2);

struct VertexOutput {
  float4 position : SV_Position;
  float2 uv : TEXCOORD0;
  nointerpolation float4 color : TEXCOORD1;
};

VertexOutput vertex(uint id : SV_VertexID) {
  VertexOutput result;
  result.position = project_quad_vertex(
      id, bounds.xy, float4(bounds.z, 0.0, 0.0, bounds.w), pixel_to_clip
  );
  result.uv = quad_vertex_pixels(id, uv_rect.xy, float4(uv_rect.z, 0.0, 0.0, uv_rect.w));
  result.color = tint;
  return result;
}

float4 fragment(VertexOutput input) : SV_Target0 {
  return atlas.Sample(atlas_sampler, input.uv) * input.color;
}
