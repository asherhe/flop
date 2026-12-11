// Included after the Sun transmittance texture and sampler declarations.

// Cosine margin equivalent to about half a degree on either side of the local horizon.
static const float sun_fade_width = 0.01;

float3 sunlight_transmittance(
    float radius_squared, float sun_projection, float shell_radius,
    float shell_horizon, float2 lut_size
) {
  const float horizon = sqrt(max(0.0, radius_squared - 1.0));
  const float radius = sqrt(radius_squared);
  const float relative_cosine = (sun_projection + horizon) / radius;
  const float visibility = smoothstep(-sun_fade_width, sun_fade_width, relative_cosine);
  if (visibility <= 0.0) return 0.0;

  // For a partially visible Sun below the local horizon, use the clear tangent path.
  const float projection = max(sun_projection, -horizon);
  const float distance = sqrt(max(0.0, shell_radius * shell_radius - radius_squared + projection * projection))
      - projection;
  const float shortest = max(0.0, shell_radius - radius);
  const float longest = horizon + shell_horizon;
  const float2 coordinate =
      saturate(float2((distance - shortest) / (longest - shortest), horizon / shell_horizon));
  const float2 uv = (0.5 + coordinate * (lut_size - 1.0)) / lut_size;
  return visibility * sun_transmittance_lut.SampleLevel(sun_transmittance_sampler, uv, 0).rgb;
}
