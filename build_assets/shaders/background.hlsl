// star field background drawn into the scene buffer before geometry, so the
// exposure stage in post fades it near the sun and reveals it in deep space.
cbuffer BackgroundFrame : register(b0, space3) {
  // xy: cosine and sine of the camera orientation, z: background tiles per
  // drawable pixel, w: unused
  float4 orientation_scale;
  // xy: drawable extent in pixels used to find screen center
  // zw: brightness scale and unused
  float4 extent_brightness;
  // linear-rgb grey tint multiplied into the sampled stars
  float4 tint;
};

[[vk::combinedImageSampler]] Texture2D stars : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState stars_sampler : register(s0, space2);

float4 vertex(uint id : SV_VertexID) : SV_Position {
  // fullscreen triangle in clip space
  float2 uv = float2((id << 1) & 2, id & 2);
  return float4(uv.x * 2 - 1, 1 - uv.y * 2, 0, 1);
}

float4 fragment(float4 position : SV_Position) : SV_Target0 {
  const float cosine = orientation_scale.x;
  const float sine = orientation_scale.y;
  const float tiles_per_pixel = orientation_scale.z;
  const float2 center = extent_brightness.xy * 0.5;
  const float brightness = extent_brightness.z;

  // offset from screen center carries no camera translation, so the field does
  // not slide as the camera center moves.
  const float2 offset = position.xy - center;
  // rotate into world orientation so stars stay fixed as the camera angle changes
  const float2 rotated = float2(
      cosine * offset.x - sine * offset.y, sine * offset.x + cosine * offset.y
  );
  const float2 uv = rotated * tiles_per_pixel;

  // the texture samples with sRGB decode to linear via its sRGB format
  const float3 field = stars.Sample(stars_sampler, uv).rgb;
  return float4(field * tint.rgb * brightness, 1.0);
}
