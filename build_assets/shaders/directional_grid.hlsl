#include "fullscreen_triangle.hlsli"

cbuffer DirectionalGrid : register(b0, space3) {
  float2 view_size;
  float4 sun;       // camera-relative center, radius, reference distance
  float4 body;      // camera-relative center, radius, atmosphere height
  float2 density;   // inverse Rayleigh and Mie scale heights
  float3 rayleigh_extinction;
  float3 mie_extinction;
  float4 shine_body; // camera-relative center, radius
  float2 shine_sun_direction;
  float3 shine_color; // linear tint with incident sunlight and authored strength
};

static const float pi = 3.14159265358979323846;

float cross_2d(float2 a, float2 b) {
  return a.x * b.y - a.y * b.x;
}

float half_chord(float radius, float impact) {
  return sqrt(max(0.0, (radius - impact) * (radius + impact)));
}

// optical depth along the forward ray, clipped to the source and the atmosphere
float3 transmittance(float2 body_to_receiver, float2 direction, float source_distance,
                     float far_chord_fraction, float solar_limb_distance = 0.0) {
  float radius = body.z, shell = radius + body.w;
  if (body.w <= 0.0) return 1.0;
  if (solar_limb_distance > 0.0 && solar_limb_distance < radius) {
    // The mean-radius atmosphere begins at sea level even where terrain lies below it.
    body_to_receiver *= radius / solar_limb_distance;
    solar_limb_distance = radius;
  }
  float impact = abs(cross_2d(body_to_receiver, direction));
  if (impact >= shell) return 1.0;

  float t = -dot(body_to_receiver, direction);
  if (impact < radius && t > 0.0 && solar_limb_distance >= radius) {
    // Once the center ray is blocked, represent the exposed portion of the
    // disc by its limiting ray at the limb, ending at the point of contact.
    // The shrinking segment into the solid would brighten the exposed disc.
    impact = radius;
    t = half_chord(solar_limb_distance, radius);
    far_chord_fraction = 0.0;
  }
  float h = half_chord(shell, impact);
  float begin = max(0.0, t - h);
  float end = min(source_distance, t + h);
  if (impact < radius) {
    float solid = half_chord(radius, impact);
    float entry = t - solid, exit = t + solid;
    if (entry >= 0.0) {
      end = min(end, entry);
    } else if (exit > 0.0) {
      // a texel can lie beneath the mean surface. only an outgoing ray reaches
      // the near atmosphere; an incoming ray has no unobstructed near segment
      if (t > 0.0) return 1.0;
      begin = max(begin, exit);
    }
  } else if (t > begin) {
    // At a grazing center ray the neighboring blocked rays only traverse the
    // near half of the shell. Restore the far half as the solar disc clears
    // the limb so the column meets the clipped interval at tangency.
    end = lerp(min(end, t), end, far_chord_fraction);
  }
  if (end <= begin) return 1.0;

  static const uint samples = 64;
  float2 column = 0.0;
  float span = end - begin;
  float start = begin - t;
  [loop]
  for (uint i = 0; i < samples; ++i) {
    float u0 = float(i) / samples;
    float u1 = float(i + 1) / samples;
    float u = (u0 + u1) * 0.5;
    float along = start + span * u * u;
    float altitude = max(0.0, length(float2(impact, along)) - radius);
    column += exp(-altitude * density) * (span * (u1 * u1 - u0 * u0));
  }
  return exp(-rayleigh_extinction * column.x - mie_extinction * column.y);
}

// segment area in units of its circle's squared radius
float segment_area(float angle) {
  // avoid cancellation for a small cap on a very large occluder
  return angle < 0.02 ? (2.0 / 3.0) * angle * angle * angle
                      : angle - sin(angle) * cos(angle);
}

float disc_visibility(float sun_angle, float occluder_angle, float separation) {
  if (separation >= occluder_angle + sun_angle) return 1.0;
  if (occluder_angle >= separation + sun_angle) return 0.0;
  if (sun_angle >= separation + occluder_angle) {
    float ratio = occluder_angle / sun_angle;
    return saturate(1.0 - ratio * ratio);
  }

  // locate the common chord in units of the sun's angular radius
  float ratio = occluder_angle / sun_angle;
  float distance = separation / sun_angle;
  float chord = clamp((1.0 + (distance - ratio) * (distance + ratio)) / (2.0 * distance),
                      -1.0, 1.0);
  float half_width = sqrt(max(0.0, (1.0 - chord) * (1.0 + chord)));
  float overlap = segment_area(atan2(half_width, chord)) +
                  ratio * ratio * segment_area(atan2(half_width, distance - chord));
  return saturate(1.0 - overlap / pi);
}

struct DirectionalLight {
  float4 direction_spread;
  float4 color;
};

DirectionalLight sample_sun(float2 receiver, float2 body_to_receiver) {
  DirectionalLight light = (DirectionalLight)0;
  float2 to_sun = sun.xy - receiver;
  float distance = length(to_sun);
  if (sun.z <= 0.0 || distance <= 0.0) return light;
  float2 direction = to_sun / distance;
  float angle = asin(saturate(sun.z / distance));
  float visibility = 1.0;
  float far_chord_fraction = 1.0;
  float body_distance = length(body_to_receiver);
  float solar_limb_distance = 0.0;
  if (body.z > 0.0 && body_distance < distance) {
    float2 to_body = body_distance > 0.0 ? -body_to_receiver / body_distance : direction;
    float separation = abs(atan2(cross_2d(direction, to_body), dot(direction, to_body)));
    float occluder_angle = asin(saturate(body.z / max(body_distance, body.z)));
    visibility = disc_visibility(angle, occluder_angle, separation);
    far_chord_fraction = smoothstep(0.0, angle, separation - occluder_angle);
    solar_limb_distance = body_distance;
  }
  float intensity = sun.w / distance;
  intensity *= intensity;
  // set z to 0.3 so that parts facing the viewer are better illuminated; the
  // lighting pass normalizes this before taking the diffuse dot product.
  light.direction_spread = float4(normalize(float3(direction, 0.3)), angle);
  light.color = float4(
      intensity * transmittance(
          body_to_receiver, direction, distance, far_chord_fraction, solar_limb_distance),
      visibility);
  return light;
}

DirectionalLight sample_shine(float2 receiver, float2 body_to_receiver) {
  DirectionalLight light = (DirectionalLight)0;
  if (shine_body.z <= 0.0) return light;

  float2 body_to_point = receiver - shine_body.xy;
  float distance = length(body_to_point);
  if (distance <= 0.0) return light;
  float2 radial = body_to_point / distance;
  float radius = shine_body.z * 0.999;
  float visible = max(distance - radius, 1.0) / distance;
  float signed_angle = atan2(cross_2d(shine_sun_direction, radial),
                             dot(shine_sun_direction, radial));
  float angle = abs(signed_angle);
  float fraction = saturate((pi * 0.5 + 1.0 + visible - angle) / (2.0 * visible));
  float average = pi * 0.5 * visible * (1.0 - fraction * (1.0 - angle / pi));
  float angle_effect = saturate(1.3 - (angle - average) / (pi * 0.5));
  float rotation = -sign(signed_angle) * average;
  float c = cos(rotation), s = sin(rotation);
  float2 to_source = radius * float2(c * radial.x - s * radial.y, s * radial.x + c * radial.y)
                     - body_to_point;
  float source_distance = length(to_source);
  if (source_distance <= 0.0) return light;
  float2 direction = to_source / source_distance;
  float ratio = saturate(radius / distance);
  float light_size = asin(ratio) * min(pi * 0.25, fraction * (1.0 - angle / pi));
  float sine = sin(light_size);
  float strength = 0.5 * fraction * angle_effect * ratio * ratio;
  light.direction_spread = float4(direction, 0.0, sine / (sine + 1.0));
  light.color = float4(shine_color * strength *
                       transmittance(body_to_receiver, direction, source_distance, 1.0), 1.0);
  return light;
}

struct GridOutput {
  float4 sun_direction_spread : SV_Target0;
  float4 sun_color : SV_Target1;
  float4 shine_direction_spread : SV_Target2;
  float4 shine_color : SV_Target3;
};

GridOutput fragment(FullscreenVertex input) {
  float2 receiver = (input.uv - 0.5) * float2(view_size.x, -view_size.y);
  float2 body_to_receiver = receiver - body.xy;
  DirectionalLight direct = sample_sun(receiver, body_to_receiver);
  DirectionalLight reflected = sample_shine(receiver, body_to_receiver);
  GridOutput output;
  output.sun_direction_spread = direct.direction_spread;
  output.sun_color = direct.color;
  output.shine_direction_spread = reflected.direction_spread;
  output.shine_color = reflected.color;
  return output;
}
