[[vk::combinedImageSampler]] Texture2D<float> grid : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState grid_sampler : register(s0, space2);

struct VertexOutput {
  float4 position : SV_Position;
  float2 uv : TEXCOORD0;
};

VertexOutput vertex(uint id : SV_VertexID) {
  const float2 uv = float2(id & 1, id >> 1);
  VertexOutput result;
  result.position = float4(uv.x * 2 - 1, 1 - uv.y * 2, 0, 1);
  result.uv = uv;
  return result;
}

float4 fragment(VertexOutput input) : SV_Target0 {
  // lift the grid above the SOI fill without adding to its coverage
  const float light = grid.SampleLevel(grid_sampler, input.uv, 0) * 0.040;
  return float4(light.xxx, 0);
}
