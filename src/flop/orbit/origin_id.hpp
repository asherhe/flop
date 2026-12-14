#pragma once

#include <cstdint>

namespace flop::orbit {

// runtime id assigned by the manager, scoped to its origin hierarchy. zero is unassigned.
enum class OriginId : std::uint32_t {};

} // namespace flop::orbit
