#pragma once

#include <algorithm>
#include <cstdint>
#include <functional>
#include <optional>
#include <string_view>
#include <vector>

#include "flop/config/load.hpp"

namespace flop::config::detail {

enum class ReadMode : std::uint8_t { create, override };
enum class Required : std::uint8_t { no, on_create };

// Track the fields read by one mapping so unknown keys need no separate allowlist.
class MapReader {
public:
  explicit MapReader(const ConfigView &value, ReadMode mode = ReadMode::create) :
      value_(value), mode_(mode) {}

  [[nodiscard]] ReadMode mode() const noexcept { return mode_; }

  template <class T, class Decode>
  void assign(
      std::string_view key, T &destination, Decode decode, Required required = Required::no
  ) {
    if (const auto field = read(key, required)) destination = std::invoke(decode, *field);
  }

  [[nodiscard]] std::optional<ConfigView> read(
      std::string_view key, Required required = Required::no
  ) {
    keys_.push_back(key);
    if (mode_ == ReadMode::create && required == Required::on_create) return value_.required(key);
    return value_.optional(key);
  }

  void ignore_mapping(std::string_view key) {
    if (const auto field = read(key)) static_cast<void>(field->entries());
  }

  void finish(std::string_view message = "Unknown field") const {
    for (const auto &entry : value_.entries()) {
      if (std::ranges::find(keys_, entry.key) == keys_.end())
        entry.value.fail(entry.value.mark(), message);
    }
  }

private:
  const ConfigView &value_;
  ReadMode mode_;
  std::vector<std::string_view> keys_;
};

} // namespace flop::config::detail
