#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>

namespace flop::craft {
namespace id_detail {
// Translate persistent strings to process-local numeric handles. Never recycle a
// handle, so an old reference cannot silently target another object.
template <typename Tag> class IdTable {
public:
  static IdTable &instance() {
    static IdTable table;
    return table;
  }
  std::uint64_t intern(const std::string &value) {
    if (value.empty()) return 0;
    std::lock_guard lock(mutex_);
    const auto found = lookup_.find(value);
    if (found != lookup_.end()) return found->second;
    const auto id = static_cast<std::uint64_t>(values_.size());
    values_.push_back(value);
    lookup_.emplace(values_.back(), id);
    return id;
  }
  const std::string &lookup(std::uint64_t id) {
    std::lock_guard lock(mutex_);
    return values_.at(static_cast<std::size_t>(id));
  }

private:
  std::mutex mutex_;
  std::deque<std::string> values_{std::string{}};
  std::unordered_map<std::string, std::uint64_t> lookup_;
};
} // namespace id_detail

template <typename Tag> class RuntimeId {
public:
  RuntimeId() = default;
  explicit RuntimeId(std::string value) : id_(id_detail::IdTable<Tag>::instance().intern(value)) {}
  [[nodiscard]] const std::string &value() const {
    return id_detail::IdTable<Tag>::instance().lookup(id_);
  }
  [[nodiscard]] std::uint64_t numeric() const noexcept { return id_; }
  [[nodiscard]] bool empty() const noexcept { return id_ == 0; }
  friend bool operator==(const RuntimeId &, const RuntimeId &) = default;

private:
  std::uint64_t id_{};
};
struct PartIdTag;
struct PluginIdTag;
using PartId = RuntimeId<PartIdTag>;
using PluginId = RuntimeId<PluginIdTag>;
} // namespace flop::craft

template <typename Tag> struct std::hash<flop::craft::RuntimeId<Tag>> {
  [[nodiscard]] std::size_t operator()(flop::craft::RuntimeId<Tag> id) const noexcept {
    return std::hash<std::uint64_t>{}(id.numeric());
  }
};
