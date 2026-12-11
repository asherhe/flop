#include "../quad_geometry.hlsli"

cbuffer Camera : register(b0, space1) {
  float4 pixel_to_clip;
};

cbuffer UiSprite : register(b1, space1) {
  float4 bounds;
  float4 uv_rect;
  float4 tint;
  float4 rotation_axes; // unit x and y axes in target pixels
  float white_opacity; // opacity multiplier for pure white atlas texels
};

[[vk::combinedImageSampler]] Texture2D atlas : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState atlas_sampler : register(s0, space2);

struct VertexOutput {
  float4 position : SV_Position;
  float2 uv : TEXCOORD0;
  nointerpolation float4 color : TEXCOORD1;
  nointerpolation float white_opacity : TEXCOORD2;
};

VertexOutput vertex(uint id : SV_VertexID) {
  VertexOutput result;
  const float2 x_axis = rotation_axes.xy * bounds.z;
  const float2 y_axis = rotation_axes.zw * bounds.w;
  const float2 origin = bounds.xy + (bounds.zw - x_axis - y_axis) * 0.5;
  result.position = project_quad_vertex(id, origin, float4(x_axis, y_axis), pixel_to_clip);
  result.uv = quad_vertex_pixels(id, uv_rect.xy, float4(uv_rect.z, 0.0, 0.0, uv_rect.w));
  result.color = tint;
  result.white_opacity = white_opacity;
  return result;
}

float4 fragment(VertexOutput input) : SV_Target0 {
  float4 texel = atlas.Sample(atlas_sampler, input.uv);
  if (all(texel.rgb == float3(1.0, 1.0, 1.0))) texel.a *= input.white_opacity;
  return texel * input.color;
}
