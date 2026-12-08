cbuffer Camera : register(b0, space1) {
  float4 pixel_to_clip;
};

float4 vertex(float2 position_pixels : TEXCOORD0) : SV_Position {
  return float4(position_pixels * pixel_to_clip.xy + pixel_to_clip.zw, 0.0, 1.0);
}

float4 fragment() : SV_Target0 {
  return float4(0.33, 0.68, 0.88, 1.0);
}
