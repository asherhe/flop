cbuffer Camera : register(b0, space1) {
  float4 pixel_to_clip;
};

cbuffer TrajectoryStyle : register(b0, space3) {
  // Linear RGB and straight alpha for the strip.
  float4 trajectory_color;
};

float4 vertex(float2 position_pixels : TEXCOORD0) : SV_Position {
  return float4(position_pixels * pixel_to_clip.xy + pixel_to_clip.zw, 0.0, 1.0);
}

float4 fragment() : SV_Target0 {
  return trajectory_color;
}
