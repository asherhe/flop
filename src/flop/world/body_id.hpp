#pragma once

#include <cstdint>

namespace flop::world {

// runtime identity scoped to one Universe. names remain the authored identity.
enum class BodyId : std::uint32_t { invalid = 0 };

} // namespace flop::world
