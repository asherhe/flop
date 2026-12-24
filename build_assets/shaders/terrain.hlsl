cbuffer Camera : register(b0, space1) {
  float4 pixel_to_clip;
};

cbuffer TerrainLighting : register(b0, space3) {
  // linear rgb albedo with straight alpha
  float4 terrain_albedo;
  // direction toward the sun in world xy with zero z, matching the craft lit sprite
  float4 sun_direction;
};

[[vk::combinedImageSampler]] Texture2D local_light : register(t0, space2);
[[vk::combinedImageSampler]] SamplerState local_light_sampler : register(s0, space2);

struct VertexOutput {
  float4 position : SV_Position;
  // local radial up in world xy
  float2 up : TEXCOORD0;
  // incident sun color attenuated through the atmosphere at the surface vertex
  float3 sun_color : TEXCOORD1;
};

VertexOutput vertex(
    float2 position_pixels : TEXCOORD0, float2 up : TEXCOORD1, float3 sun_color : TEXCOORD2
) {
  VertexOutput result;
  result.position = float4(position_pixels * pixel_to_clip.xy + pixel_to_clip.zw, 0.5, 1.0);
  result.up = up;
  result.sun_color = sun_color;
  return result;
}

float4 fragment(VertexOutput input) : SV_Target0 {
  float3 normal = float3(normalize(input.up), 0.0);
  // set z to 0.3 so that the surface is better illuminated, as in the craft lit sprite
  float3 light_direction = normalize(float3(sun_direction.xy, 0.3));
  float3 shaded = terrain_albedo.rgb * input.sun_color * saturate(dot(normal, light_direction));
  uint light_width, light_height;
  local_light.GetDimensions(light_width, light_height);
  shaded += terrain_albedo.rgb *
            local_light.Sample(local_light_sampler, input.position.xy / float2(light_width, light_height)).rgb;
  return float4(shaded, terrain_albedo.a);
}
