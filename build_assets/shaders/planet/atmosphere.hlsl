#include "../quad_geometry.hlsli"

cbuffer Atmosphere : register(b0, space3) {
  float4 disc;
  float4 sun;
  float4 density;
  float4 rayleigh;
  float4 mie;
  float4 mie_absorption;
  float show_sample_count;
  float output_transmittance;
  float4 eye;
  float4 ray;
  float4 depth_uv;
};

[[vk::combinedImageSampler]] Texture2D transmittance_lut : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState transmittance_sampler : register(s0, space2);
[[vk::combinedImageSampler]] Texture2D sun_transmittance_lut : register(t1, space2);
[[vk::combinedImageSampler]] SamplerState sun_transmittance_sampler : register(s1, space2);
[[vk::combinedImageSampler]] Texture2D scene_depth : register(t2, space2);
[[vk::combinedImageSampler]] SamplerState scene_depth_sampler : register(s2, space2);
[[vk::combinedImageSampler]] Texture2D blue_noise : register(t3, space2);
[[vk::combinedImageSampler]] SamplerState blue_noise_sampler : register(s3, space2);

#include "sun_transmittance.hlsli"

float4 vertex(uint id : SV_VertexID) : SV_Position {
  return project_quad_vertex(id, float2(0, 0), float4(1, 0, 0, 1), float4(2, -2, -1, 1));
}

float3 scatter(float2 ray, float3 light_direction, float2 phase) {
  const float ray_squared = dot(ray, ray);
  const float shell_squared = disc.w * disc.w;
  if (ray_squared >= shell_squared) return 0.0;

  const float front = sqrt(shell_squared - ray_squared);
  const bool covered = ray_squared <= 1.0;
  const float sun_side = dot(float2(ray.x, -ray.y), light_direction.xy);
  const float shell_horizon = sqrt(shell_squared - 1.0);
  // The shadow margin reaches its maximum at the near shell for a ground ray,
  // or at the sunnier shell endpoint for a ray through both halves.
  const float sunniest_projection =
      sun_side + front * (covered ? light_direction.z : abs(light_direction.z));
  const float roundoff_margin = 1e-5;
  [branch] if (sunniest_projection + shell_horizon + sun_fade_width * disc.w < -roundoff_margin)
    return 0.0;

  const float closest = covered ? sqrt(max(0.0, 1.0 - ray_squared)) : 0.0;
  const float span = front - closest;
  // Concentrate samples near the ground or tangent point. Integrate z = span * u^3
  // with two Gauss points per interval, weighting each by dz/du.
  // More depth samples where the solar shadow crosses the view ray.
  const int intervals = abs(sun_side) < 0.35 ? 16 : 8;
  uint sun_width, sun_height;
  sun_transmittance_lut.GetDimensions(sun_width, sun_height);
  const float2 lut_size = float2(sun_width, sun_height);
  const float offset = 0.5 / sqrt(3.0);
  float3 atmospheric_light = 0.0;
  float3 far_light = 0.0;
  float3 transmittance = 1.0;
  [loop] for (int i = 0; i < 2 * intervals; ++i) {
    const float u = 1.0 - (i / 2 + 0.5 + ((i & 1) ? offset : -offset)) / intervals;
    const float depth = closest + span * u * u * u;
    const float step_size = 3.0 * span * u * u / (2 * intervals);
    const float radius_squared = ray_squared + depth * depth;
    const float altitude = max(0.0, sqrt(radius_squared) - 1.0);
    const float2 optical_depth = exp(-altitude * density.xy) * step_size;
    const float3 rayleigh_depth = rayleigh.rgb * optical_depth.x;
    const float3 mie_depth = mie.rgb * optical_depth.y;
    const float3 extinction = rayleigh_depth + mie_depth + mie_absorption.rgb * optical_depth.y;
    const float3 step_transmittance = exp(-extinction);
    // Integrate attenuation across each sample, including optically thick paths on Gus.
    const float3 weight = (1.0 - step_transmittance) / max(extinction, 1e-4);
    const float3 scattered = lerp(1.0, weight, step(1e-4, extinction)) *
        (phase.x * rayleigh_depth + phase.y * mie_depth);
    const float sun_depth = depth * light_direction.z;
    atmospheric_light += transmittance * scattered *
        sunlight_transmittance(radius_squared, sun_side + sun_depth, disc.w, shell_horizon, lut_size);
    // The two halves share density and extinction. The Sun illuminates them differently.
    if (!covered) {
      far_light = scattered *
          sunlight_transmittance(radius_squared, sun_side - sun_depth, disc.w, shell_horizon, lut_size) +
          step_transmittance * far_light;
    }
    transmittance *= step_transmittance;
  }
  if (!covered) atmospheric_light += transmittance * far_light;
  return atmospheric_light;
}

float3 lookup_transmittance(float impact, bool ground) {
  const float coordinate = ground ? sqrt(saturate(1.0 - impact * impact))
                                  : saturate((impact - 1.0) / (disc.w - 1.0));
  const float u = (0.5 + coordinate * (density.w - 1.0)) / density.w;
  // Sample each row at its center to preserve the discontinuity at the limb.
  const float v = ground ? 0.25 : 0.75;
  return transmittance_lut.SampleLevel(transmittance_sampler, float2(u, v), 0).rgb;
}

int ray_budget(float2 center, float impact) {
  if (abs(impact - 1.0) > 2.0 * disc.z) return 1;

  const float2 distance = abs(center);
  const float half_width = 0.5 * disc.z;
  const float inner = length(max(0.0, distance - half_width));
  const float outer = length(distance + half_width);
  const float3 inner_t = lookup_transmittance(inner, inner < 1.0 || outer <= 1.0);
  const float3 outer_t = lookup_transmittance(outer, outer <= 1.0);
  float3 low = min(inner_t, outer_t);
  if (inner < 1.0 && outer > 1.0) {
    // Transmission decreases toward the limb on either side. The full tangent
    // path is darker than the ground-ending limit, so it supplies the minimum.
    low = min(low, lookup_transmittance(1.0, false));
  }
  const float3 variation = max(inner_t, outer_t) - low;
  const float range = max(variation.r, max(variation.g, variation.b));
  if (range <= 1.0 / 64.0) return 1;
  return range <= 1.0 / 16.0 ? 4 : 8;
}

float2 radial_sample_offset(float2 radial, int ray_pair, int rays) {
  const float wide = max(abs(radial.x), abs(radial.y));
  const float narrow = min(abs(radial.x), abs(radial.y));
  const float area = (ray_pair + 0.5) / rays;
  // Invert the projected square's area to get offsets for equal-area rays.
  const float offset = area * wide < 0.5 * narrow
      ? 0.5 * (wide + narrow) - sqrt(2.0 * wide * narrow * area)
      : wide * (0.5 - area);
  return radial * (offset * disc.z);
}

float3 scene_transmittance(float2 center, float impact) {
  // The opaque surface was drawn using coverage and depth at the texel center.
  [branch] if (dot(center, center) <= 1.0) return lookup_transmittance(impact, true);
  const int rays = ray_budget(center, impact);
  if (rays == 1) return lookup_transmittance(impact, false);

  const float2 radial = center / impact;
  float3 transmission = 0.0;
  [loop] for (int i = 0; i < rays / 2; ++i) {
    const float2 offset = radial_sample_offset(radial, i, rays);
    // A sky texel stays uncovered. A subray below the limb uses tangent transmission.
    // The sky lookup clamps to the tangent value below 1 and to unity outside the shell.
    transmission += lookup_transmittance(length(center + offset), false);
    transmission += lookup_transmittance(length(center - offset), false);
  }
  return transmission / rays;
}

float4 perspective_atmosphere(float2 position) {
  const float2 image = ray.xy + position * ray.z;
  const float3 direction = normalize(float3(image.x, -image.y, -1.0));
  const float projected_eye = dot(eye.xyz, direction);
  const float shell_squared = disc.w * disc.w;
  const float shell_offset = eye.w - (shell_squared - 1.0);
  const float shell_discriminant = projected_eye * projected_eye - shell_offset;
  if (shell_discriminant <= 0.0) return float4(output_transmittance.xxx, 0.0);
  const float shell_distance = sqrt(shell_discriminant);
  const float back = -projected_eye + shell_distance;
  if (back <= 0.0) return float4(output_transmittance.xxx, 0.0);
  const float front = max(0.0, shell_offset / back);

  // depth 1 denotes background; finite depth encodes axial distance relative to the image plane
  const float depth = scene_depth.SampleLevel(scene_depth_sampler, depth_uv.xy + position * depth_uv.zw, 0).r;
  const float distance = depth < 1.0 ? eye.z * depth / ((1.0 - depth) * -direction.z) : back;
  const float end = max(front, min(back, distance));
  const float closest = clamp(-projected_eye, front, end);
  const float3 light_direction = normalize(sun.xyz);
  const float cos_theta = -dot(light_direction, direction);
  const float g = density.z;
  const float pi = 3.14159265;
  const float2 phase = float2(
      3.0 * (1.0 + cos_theta * cos_theta) / (16.0 * pi),
      (1.0 - g * g) / (4.0 * pi * pow(1.0 + g * g - 2.0 * g * cos_theta, 1.5)));
  uint sun_width, sun_height;
  sun_transmittance_lut.GetDimensions(sun_width, sun_height);
  const float2 lut_size = float2(sun_width, sun_height);
  const float horizon = sqrt(shell_squared - 1.0);
  float3 transmission = 1.0;
  float3 color = 0.0;

  // provisional quadrature budget, concentrated toward the closest point on each side
  // blue noise jitters each sample within its stratum so quadrature error
  // decorrelates between neighboring pixels instead of forming contour bands
  // the offset depends only on screen position so it is stable across frames and
  // identical for the attenuation and scattering passes of the same ray
  const float jitter = blue_noise.SampleLevel(blue_noise_sampler, position / 128.0, 0).r;
  const int samples = 12;
  [loop] for (int i = 0; i < 2 * samples; ++i) {
    const bool near_side = i < samples;
    const float span = near_side ? closest - front : end - closest;
    if (span <= 0.0) continue;
    const int stratum = near_side ? samples - i - 1 : i - samples;
    const float u = (stratum + jitter) / samples;
    const float distance = closest + (near_side ? -1.0 : 1.0) * span * u * u;
    // each weight is the exact stratum width so the steps cover the full span
    const float step_size = span * (2 * stratum + 1) / (samples * samples);
    const float radius_offset = eye.w + distance * (2.0 * projected_eye + distance);
    const float radius_squared = max(1.0, 1.0 + radius_offset);
    const float altitude = max(0.0, radius_offset / (sqrt(radius_squared) + 1.0));
    const float2 optical_depth = exp(-altitude * density.xy) * step_size;
    const float3 rayleigh_depth = rayleigh.rgb * optical_depth.x;
    const float3 mie_depth = mie.rgb * optical_depth.y;
    const float3 extinction = rayleigh_depth + mie_depth + mie_absorption.rgb * optical_depth.y;
    const float3 step_transmission = exp(-extinction);
    const float3 weight = lerp(
        1.0, (1.0 - step_transmission) / max(extinction, 1e-4), step(1e-4, extinction));
    if (output_transmittance == 0.0) {
      const float3 sample_position = eye.xyz + distance * direction;
      color += transmission * weight * (phase.x * rayleigh_depth + phase.y * mie_depth) *
          sunlight_transmittance(radius_squared, dot(sample_position, light_direction), disc.w, horizon, lut_size);
    }
    transmission *= step_transmission;
  }
  if (output_transmittance == 0.0) return float4(color * (pi * sun.w), 0.0);
  const float opacity = 1.0 - saturate(dot(transmission, float3(0.2126, 0.7152, 0.0722)));
  return float4(transmission, opacity);
}

float4 fragment(float4 position : SV_Position) : SV_Target0 {
  [branch] if (ray.z > 0.0) return perspective_atmosphere(position.xy);
  const float2 center = disc.xy + position.xy * disc.z;
  if (disc.w <= 1.0) return float4(output_transmittance.xxx, 0.0);
  const float impact = length(center);
  [branch] if (show_sample_count > 0.0) {
    const float inner = length(max(0.0, abs(center) - 0.5 * disc.z));
    if (inner >= disc.w) return 0.0;
    const int rays = ray_budget(center, impact);
    // Keep the diagnostic colors below the map bloom's soft knee.
    if (rays == 1) return float4(0.015, 0.08, 0.32, 1.0); // blue
    if (rays == 4) return float4(0.025, 0.38, 0.16, 1.0); // green
    return float4(0.40, 0.10, 0.008, 1.0); // orange
  }
  [branch] if (output_transmittance > 0.0) {
    const float3 transmission = scene_transmittance(center, impact);
    // Use linear luminance for coverage so the halo fades UI without tinting it.
    const float opacity = 1.0 - saturate(dot(transmission, float3(0.2126, 0.7152, 0.0722)));
    return float4(transmission, opacity);
  }

  const int rays = ray_budget(center, impact);
  const float3 light_direction = normalize(sun.xyz);
  const float cos_theta = light_direction.z; // The camera is on the +z side.
  const float g = density.z;
  const float pi = 3.14159265;
  const float2 phase = float2(
      3.0 * (1.0 + cos_theta * cos_theta) / (16.0 * pi),
      (1.0 - g * g) / (4.0 * pi * pow(1.0 + g * g - 2.0 * g * cos_theta, 1.5)));
  // Surface diffuse lighting uses irradiance divided by pi as its sunlight unit.
  const float irradiance = pi * sun.w;
  [branch] if (rays == 1)
    return float4(scatter(center, light_direction, phase) * irradiance, 0.0);

  const float2 radial = center / impact;
  float3 light = 0.0;
  [loop] for (int i = 0; i < rays / 2; ++i) {
    const float2 step = radial_sample_offset(radial, i, rays);
    light += scatter(center + step, light_direction, phase);
    light += scatter(center - step, light_direction, phase);
  }
  return float4(light * (irradiance / rays), 0.0);
}
