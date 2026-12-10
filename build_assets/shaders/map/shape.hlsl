#include "../quad_geometry.hlsli"

cbuffer Camera : register(b0, space1) {
  float4 pixel_to_clip;
};

cbuffer MapShape : register(b1, space1) {
  float4 bounds;
  float3 silhouette;
  float4 shape_color;
};

struct VertexOutput {
  float4 position : SV_Position;
  float2 offset : TEXCOORD0;
  nointerpolation float4 color : TEXCOORD1;
};

VertexOutput vertex(uint id : SV_VertexID) {
  const float2 pixels = quad_vertex_pixels(id, bounds.xy, float4(bounds.z, 0.0, 0.0, bounds.w));
  VertexOutput result;
  result.position = float4(pixels * pixel_to_clip.xy + pixel_to_clip.zw, 0.0, 1.0);
  result.offset = (pixels - silhouette.xy) / silhouette.z;
  result.color = shape_color;
  return result;
}

float4 fragment(VertexOutput input) : SV_Target0 {
  clip(1.0 - dot(input.offset, input.offset));
  return input.color;
}
