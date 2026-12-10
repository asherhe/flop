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
  float2 offset : TEXCOORD0;
  nointerpolation float kind : TEXCOORD1;
  nointerpolation float4 color : TEXCOORD2;
};

VertexOutput vertex(uint id : SV_VertexID) {
  const float2 pixels = quad_vertex_pixels(id, bounds.xy, float4(bounds.z, 0.0, 0.0, bounds.w));
  VertexOutput result;
  result.position = float4(pixels * pixel_to_clip.xy + pixel_to_clip.zw, 0.0, 1.0);
  result.offset = (pixels - silhouette.xy) / silhouette.z;
  result.kind = silhouette.w;
  result.color = shape_color;
  return result;
}

float4 fragment(VertexOutput input) : SV_Target0 {
  const float2 offset = input.offset;
  const float radius_squared = dot(offset, offset);
  float distance = radius_squared;
  // ShapeKind values in MapPass.
  switch ((int)input.kind) {
    case 1: distance = abs(offset.x) + abs(offset.y); break;
    case 2: distance = max(2.0 * abs(offset.x) - offset.y, offset.y); break;
    case 3: distance = max(2.0 * abs(offset.x) + offset.y, -offset.y); break;
    case 4: distance = max(radius_squared, 1.4 - radius_squared); break;
  }
  clip(1.0 - distance);
  return input.color;
}
