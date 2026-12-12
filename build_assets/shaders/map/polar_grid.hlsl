[[vk::combinedImageSampler]] Texture2D<float4> grid_clips : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState grid_clip_sampler : register(s0, space2);

cbuffer PolarGrid : register(b0, space3) {
  float4 reference_pixel; // xy: reference point, z: map pixels per texel, w: clip texture texel width
  float4 radial; // xy: outward unit vector, z: reference radius, w: ring phase in pixels
  float4 spacing; // x: ring interval, y: angle interval, z: spoke phase, w: clip index
};

float4 vertex(uint id : SV_VertexID) : SV_Position {
  float2 uv = float2(id & 1, id >> 1);
  return float4(uv.x * 2 - 1, 1 - uv.y * 2, 0, 1);
}

float distance_to_ring(float radius, float interval) {
  return abs(radius - round(radius / interval) * interval);
}

float radius_change(float2 offset, float4 anchor, float radius) {
  // Evaluate the radius change separately so distant centers retain subpixel detail.
  return dot(2 * anchor.xy * anchor.z + offset, offset) / max(radius + anchor.z, 1e-6);
}

float4 fragment(float4 position : SV_Position) : SV_Target0 {
  const float2 offset = position.xy * reference_pixel.z - reference_pixel.xy;
  int region = int(spacing.w);
  // The root is unbounded. Clip to every ancestor circle in the remaining chain.
  while (region > 0) {
    const float clip_x = (2 * region + 0.5) * reference_pixel.w;
    const float4 circle = grid_clips.SampleLevel(grid_clip_sampler, float2(clip_x, 0.5), 0);
    const float distance = radius_change(offset, circle, length(circle.xy * circle.z + offset));
    clip(-circle.w - distance);
    region = int(grid_clips.SampleLevel(
        grid_clip_sampler, float2(clip_x + reference_pixel.w, 0.5), 0).x);
  }

  const float2 from_origin = radial.xy * radial.z + offset;
  const float radius = length(from_origin);
  const float radial_delta = radius_change(offset, radial, radius);
  const float ring_distance = distance_to_ring(radial_delta + radial.w, spacing.x);

  const float tangential = radial.y * offset.x - radial.x * offset.y;
  const float outward = radial.z + dot(radial.xy, offset);
  const float angle_delta = radius > 0 ? atan2(tangential, outward) : 0;
  const float angle = angle_delta + spacing.z;
  const float spoke_distance = radius * abs(sin(angle - round(angle / spacing.y) * spacing.y));

  // Both line families are 2 map pixels wide and share the same sample footprint.
  const float distance = min(ring_distance, spoke_distance);
  const float coverage = saturate(0.5 + (1.0 - distance) / reference_pixel.z);
  const float opacity = coverage * 0.32;
  return float4(0.003 * opacity.xxx, opacity);
}
