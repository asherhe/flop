[[vk::combinedImageSampler]] Texture2D<float4> grid_clips : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState grid_clip_sampler : register(s0, space2);

cbuffer PolarGrid : register(b0, space3) {
  float4
      reference_pixel; // xy: reference point, z: map pixels per texel, w: clip texture texel width
  float4 radial;       // xy: outward unit vector, z: reference radius, w: ring phase in pixels
  float4 spacing;      // x: ring interval, y: angle interval, z: spoke phase, w: clip index
  float4 next_spacing; // ring interval and phase, angle interval and phase
  float4 major_rings;  // current interval and phase, next interval and phase
  float4 major_spokes; // current angle and phase, next angle and phase
  float4 lod_blend;    // ring blend, minor spoke blend, major spoke blend, reference altitude
};

// keep the minor lines at a 0.010 linear lift with the overlay's 0.040 gain
static const float minor_weight = 0.25;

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

float ring_weight(float radial_delta, float altitude, float2 minor, float2 major) {
  const float minor_line = altitude >= minor.x * 0.5
                               ? line_coverage(distance_to_ring(radial_delta + minor.y, minor.x))
                               : 0;
  const float major_line = altitude >= major.x * 0.5
                               ? line_coverage(distance_to_ring(radial_delta + major.y, major.x))
                               : 0;
  return max(minor_line * minor_weight, major_line);
}

float spoke_weight(float radius, float angle_delta, float2 step_and_phase) {
  return line_coverage(distance_to_spoke(radius, angle_delta + step_and_phase.y, step_and_phase.x));
}

float radius_change(float2 offset, float4 anchor, float radius) {
  // evaluate the radius change separately so distant centers retain subpixel detail
  return dot(2 * anchor.xy * anchor.z + offset, offset) / max(radius + anchor.z, 1e-6);
}

float fragment(float4 position : SV_Position) : SV_Target0 {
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
  const float altitude = radial_delta + lod_blend.w;
  float ring = ring_weight(radial_delta, altitude, float2(spacing.x, radial.w), major_rings.xy);
  if (lod_blend.x > 0) {
    const float next_ring = ring_weight(radial_delta, altitude, next_spacing.xy, major_rings.zw);
    ring = lerp(ring, next_ring, lod_blend.x);
  }

  const float tangential = radial.y * offset.x - radial.x * offset.y;
  const float outward = radial.z + dot(radial.xy, offset);
  const float angle_delta = radius > 0 ? atan2(tangential, outward) : 0;
  float spoke = spoke_weight(radius, angle_delta, spacing.yz);
  if (lod_blend.y > 0) {
    const float next_spoke = spoke_weight(radius, angle_delta, next_spacing.zw);
    spoke = lerp(spoke, next_spoke, lod_blend.y);
  }
  float major_spoke = spoke_weight(radius, angle_delta, major_spokes.xy);
  if (lod_blend.z > 0) {
    const float next_major_spoke = spoke_weight(radius, angle_delta, major_spokes.zw);
    major_spoke = lerp(major_spoke, next_major_spoke, lod_blend.z);
  }

  return max(ring, max(spoke * minor_weight, major_spoke));
}
