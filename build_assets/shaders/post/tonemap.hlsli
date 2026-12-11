// Hable's offset is folded into the numerator, which is normalized at the white point on the CPU.
float3 hable(float3 x, float2 numerator) {
  return x * (numerator.x * x + numerator.y) / (x * (0.15 * x + 0.50) + 0.06);
}

float3 reinhard(float3 x) {
  return x / (1.0 + x);
}

// Krzysztof Narkowicz's ACES filmic fit, applied per channel.
float3 aces_fitted(float3 x) {
  return (x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14);
}
