#include "../quad_geometry.hlsli"

cbuffer Camera : register(b0, space1) {
  float4 pixel_to_clip;
};

cbuffer MapShape : register(b1, space1) {
  float4 bounds;
  float4 silhouette;
  float4 shape_color;
};

struct VertexOutput {
  float4 position : SV_Position;
  nointerpolation float4 silhouette : TEXCOORD0;
  nointerpolation float4 color : TEXCOORD1;
};

VertexOutput vertex(uint id : SV_VertexID) {
  VertexOutput result;
  result.position = project_quad_vertex(
      id, bounds.xy, float4(bounds.z, 0.0, 0.0, bounds.w), pixel_to_clip
  );
  result.silhouette = silhouette;
  result.color = shape_color;
  return result;
}

float4 fragment(VertexOutput input) : SV_Target0 {
  float2 offset = (input.position.xy - input.silhouette.xy) / input.silhouette.z;
  float distance = input.silhouette.w > 0.0
      ? abs(offset.x) + abs(offset.y)
      : dot(offset, offset);
  clip(1.0 - distance);
  return input.color;
}
