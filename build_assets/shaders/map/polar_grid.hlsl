cbuffer PolarGrid : register(b0, space3) {
  float4 reference_pixel; // xy: reference point in map pixels, z: map pixels per texel
  float4 radial; // xy: outward unit vector, z: reference radius, w: ring phase in pixels
  float4 spacing; // x: ring interval, y: angle interval, z: spoke phase
};

float4 vertex(uint id : SV_VertexID) : SV_Position {
  float2 uv = float2(id & 1, id >> 1);
  return float4(uv.x * 2 - 1, 1 - uv.y * 2, 0, 1);
}

float distance_to_ring(float radius, float interval) {
  return abs(radius - round(radius / interval) * interval);
}

float4 fragment(float4 position : SV_Position) : SV_Target0 {
  const float2 offset = position.xy * reference_pixel.z - reference_pixel.xy;
  const float2 from_origin = radial.xy * radial.z + offset;
  const float radius = length(from_origin);
  // Evaluate the radius change separately so distant centers retain subpixel ring detail.
  const float radial_delta = dot(2 * radial.xy * radial.z + offset, offset) /
                             max(radius + radial.z, 1e-6);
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
