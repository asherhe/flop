cbuffer Camera : register(b0, space1) {
  float4 pixel_to_clip;
};

cbuffer TrajectoryStyle : register(b0, space3) {
  // Linear RGB and straight alpha at peak visibility.
  float4 trajectory_color;
  // Position of the sweep head, or negative when the sweep is inactive.
  float sweep_phase;
};

struct VertexOutput {
  float4 position : SV_Position;
  // Position in the sweep pass, or negative when the strip is not swept.
  float sweep_position : TEXCOORD0;
  float opacity : TEXCOORD1;
};

VertexOutput vertex(float2 position_pixels : TEXCOORD0, float2 sweep_and_opacity : TEXCOORD1) {
  VertexOutput result;
  result.position = float4(position_pixels * pixel_to_clip.xy + pixel_to_clip.zw, 0.0, 1.0);
  result.sweep_position = sweep_and_opacity.x;
  result.opacity = sweep_and_opacity.y;
  return result;
}

float4 fragment(VertexOutput input) : SV_Target0 {
  float4 color = trajectory_color;
  color.a *= input.opacity;
  if (sweep_phase >= 0.0 && input.sweep_position >= 0.0) {
    // The opacity drops sharply across the head and fades gradually behind it.
    const float ramp = frac(input.sweep_position - sweep_phase);
    color.a *= lerp(0.2, 1.0, ramp);
  }
  return color;
}
