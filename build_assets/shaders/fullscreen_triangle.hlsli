struct FullscreenVertex {
  float4 position : SV_Position;
  float2 uv : TEXCOORD0;
};

FullscreenVertex vertex(uint id : SV_VertexID) {
  FullscreenVertex result;
  float2 uv = float2((id << 1) & 2, id & 2);
  result.position = float4(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, 0.0, 1.0);
  result.uv = uv;
  return result;
}
