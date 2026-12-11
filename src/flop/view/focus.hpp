#pragma once

#include <string>
#include <variant>

#include "flop/world/craft_id.hpp"

namespace flop::view {

using Focus = std::variant<std::string, world::CraftId>;

} // namespace flop::view
