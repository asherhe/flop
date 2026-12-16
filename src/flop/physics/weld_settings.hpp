#pragma once

namespace flop::physics {

struct WeldSettings {
  float linear_frequency_hz;
  float angular_frequency_hz;
  float linear_damping_ratio;
  float angular_damping_ratio;
};

} // namespace flop::physics
