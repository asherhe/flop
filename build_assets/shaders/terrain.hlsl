cbuffer Camera : register(b0, space1) {
  float4 pixel_to_clip;
};

cbuffer TerrainMaterial : register(b0, space3) {
  // linear rgb albedo with straight alpha
  float4 terrain_albedo;
};

[[vk::combinedImageSampler]] Texture2D lighting : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState lighting_sampler : register(s0, space2);

float4 vertex(float2 position_pixels : TEXCOORD0) : SV_Position {
  return float4(position_pixels * pixel_to_clip.xy + pixel_to_clip.zw, 0.5, 1.0);
}

float4 fragment(float4 position : SV_Position) : SV_Target0 {
  uint width, height;
  lighting.GetDimensions(width, height);
  float3 light = lighting.Sample(lighting_sampler, position.xy / float2(width, height)).rgb;
  return float4(terrain_albedo.rgb * light, terrain_albedo.a);
}
