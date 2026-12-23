#include "quad_geometry.hlsli"

// draw an untextured particle quad in target-local pixels
cbuffer ParticleGeometry : register(b0, space1) {
  float2 origin_pixels;
  float4 xy_axis; // x-axis x/y, y-axis x/y
  float4 color;
};

cbuffer Camera : register(b1, space1) {
  float4 pixel_to_clip;
};

struct VertexOutput {
  float4 position : SV_Position;
  float4 color : COLOR0;
};

VertexOutput vertex(uint id : SV_VertexID) {
  VertexOutput result;
  result.position = project_quad_vertex(id, origin_pixels, xy_axis, pixel_to_clip);
  result.position.z = 0.5;
  result.color = color;
  return result;
}

float4 fragment(VertexOutput input) : SV_Target0 {
  if (input.color.a <= 0.0) discard;
  return input.color;
}
