cbuffer MapComposite : register(b0, space3) {
  float4 source_rect;
  float4 extents; // scene width and height, orbit width and height in scene pixels
  float gray_trajectories;
};

[[vk::combinedImageSampler]] Texture2D world : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState world_sampler : register(s0, space2);
[[vk::combinedImageSampler]] Texture2D orbits : register(t1, space2);
[[vk::combinedImageSampler]] SamplerState orbit_sampler : register(s1, space2);
[[vk::combinedImageSampler]] Texture2D coverage : register(t2, space2);
[[vk::combinedImageSampler]] SamplerState coverage_sampler : register(s2, space2);
[[vk::combinedImageSampler]] Texture2D trajectory_mask : register(t3, space2);
[[vk::combinedImageSampler]] SamplerState trajectory_sampler : register(s3, space2);

struct VertexOutput {
  float4 position : SV_Position;
  float2 uv : TEXCOORD0;
};

VertexOutput vertex(uint id : SV_VertexID) {
  float2 uv = float2(id & 1, id >> 1);
  VertexOutput result;
  result.position = float4(uv.x * 2 - 1, 1 - uv.y * 2, 0, 1);
  result.uv = uv;
  return result;
}

float trajectory_gray(float3 background) {
  const float value = max(background.r, max(background.g, background.b));
  float srgb = value <= 0.0031308 ? value * 12.92 : 1.055 * pow(value, 1.0 / 2.4) - 0.055;
  // reserve enough display contrast for the trajectory at the low point of the sweep
  srgb = saturate(max(srgb * 1.35, srgb + 48.0 / 255.0));
  return srgb <= 0.04045 ? srgb / 12.92 : pow((srgb + 0.055) / 1.055, 2.4);
}

float4 fragment(VertexOutput input) : SV_Target0 {
  // Choose the same scene texel for the processed world and surface coverage.
  float2 pixel = floor(source_rect.xy + input.uv * source_rect.zw);
  float2 center = pixel + 0.5;
  float2 uv = center / extents.xy;
  float3 background = world.SampleLevel(world_sampler, uv, 0).rgb;
  if (all(pixel < extents.zw)) {
    float4 orbit = orbits.SampleLevel(orbit_sampler, center / extents.zw, 0);
    float visible = 1.0 - coverage.SampleLevel(coverage_sampler, uv, 0).a;
    background = orbit.rgb * visible + background * (1.0 - orbit.a * visible);
    if (gray_trajectories > 0 && visible > 0) {
      const float strength =
          trajectory_mask.SampleLevel(trajectory_sampler, center / extents.zw, 0).r;
      if (strength > 0)
        background = lerp(background, trajectory_gray(background).xxx, strength * visible);
    }
  }
  return float4(background, 1);
}
