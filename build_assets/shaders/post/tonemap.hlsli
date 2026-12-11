// Hable filmic curve evaluated on linear scene rgb
float3 filmic(float3 x) {
  const float a = 0.15, b = 0.50, c = 0.10, d = 0.20, e = 0.02, f = 0.30;
  return ((x * (a * x + c * b) + d * e) / (x * (a * x + b) + d * f)) - e / f;
}

float3 reinhard(float3 x) {
  return x / (1.0 + x);
}

// Krzysztof Narkowicz's ACES filmic fit, applied per channel.
float3 aces_fitted(float3 x) {
  return (x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14);
}
