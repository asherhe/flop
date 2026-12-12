[[vk::combinedImageSampler]] Texture2D<float4> grid_clips : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState grid_clip_sampler : register(s0, space2);

cbuffer PolarGrid : register(b0, space3) {
  float4
      reference_pixel; // xy: reference point, z: map pixels per texel, w: clip texture texel width
  float4 radial;       // xy: outward unit vector, z: reference radius, w: ring phase in pixels
  float4 spacing;      // x: ring interval, y: angle interval, z: spoke phase, w: clip index
  float4 next_spacing; // ring interval and phase, angle interval and phase
  float2 lod_blend;    // ring blend, spoke blend
};

float4 vertex(uint id : SV_VertexID) : SV_Position {
  float2 uv = float2(id & 1, id >> 1);
  return float4(uv.x * 2 - 1, 1 - uv.y * 2, 0, 1);
}

float distance_to_ring(float radius, float interval) {
  return abs(radius - round(radius / interval) * interval);
}

float distance_to_spoke(float radius, float angle, float interval) {
  return radius * abs(sin(angle - round(angle / interval) * interval));
}

float line_coverage(float distance) {
  // both line families are 2 map pixels wide and share the same sample footprint
  return saturate(0.5 + (1.0 - distance) / reference_pixel.z);
}

float radius_change(float2 offset, float4 anchor, float radius) {
  // evaluate the radius change separately so distant centers retain subpixel detail
  return dot(2 * anchor.xy * anchor.z + offset, offset) / max(radius + anchor.z, 1e-6);
}

float4 fragment(float4 position : SV_Position) : SV_Target0 {
  const float2 offset = position.xy * reference_pixel.z - reference_pixel.xy;
  int region = int(spacing.w);
  // the root is unbounded, so clip only to the circles below it
  while (region > 0) {
    const float clip_x = (2 * region + 0.5) * reference_pixel.w;
    const float4 circle = grid_clips.SampleLevel(grid_clip_sampler, float2(clip_x, 0.5), 0);
    const float distance = radius_change(offset, circle, length(circle.xy * circle.z + offset));
    clip(-circle.w - distance);
    region = int(
        grid_clips.SampleLevel(grid_clip_sampler, float2(clip_x + reference_pixel.w, 0.5), 0).x
    );
  }

  const float2 from_origin = radial.xy * radial.z + offset;
  const float radius = length(from_origin);
  const float radial_delta = radius_change(offset, radial, radius);
  float ring = line_coverage(distance_to_ring(radial_delta + radial.w, spacing.x));
  if (lod_blend.x > 0) {
    const float next_ring =
        line_coverage(distance_to_ring(radial_delta + next_spacing.y, next_spacing.x));
    ring = lerp(ring, next_ring, lod_blend.x);
  }

  const float tangential = radial.y * offset.x - radial.x * offset.y;
  const float outward = radial.z + dot(radial.xy, offset);
  const float angle_delta = radius > 0 ? atan2(tangential, outward) : 0;
  float spoke = line_coverage(distance_to_spoke(radius, angle_delta + spacing.z, spacing.y));
  if (lod_blend.y > 0) {
    const float next_spoke =
        line_coverage(distance_to_spoke(radius, angle_delta + next_spacing.w, next_spacing.z));
    spoke = lerp(spoke, next_spoke, lod_blend.y);
  }

  // add light in the orbit layer so the grid stays visible as space exposure changes
  const float light = max(ring, spoke) * 0.010;
  return float4(light.xxx, 0);
}
