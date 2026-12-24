cbuffer Camera : register(b0, space1) {
  float4 pixel_to_clip;
};

struct VertexOutput {
  float4 position : SV_Position;
  float2 up : TEXCOORD0;
};

VertexOutput vertex(float2 position_pixels : TEXCOORD0, float2 up : TEXCOORD1) {
  VertexOutput result;
  result.position = float4(position_pixels * pixel_to_clip.xy + pixel_to_clip.zw, 0.5, 1.0);
  result.up = up;
  return result;
}

float4 fragment(VertexOutput input) : SV_Target0 {
  float3 normal = float3(normalize(input.up), 0.0);
  return float4(normal * 0.5 + 0.5, 1.0);
}
