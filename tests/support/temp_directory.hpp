#pragma once
#include <filesystem>
#include <random>

#include <catch2/catch_test_macros.hpp>

namespace flop::test {
namespace fs = std::filesystem;
class TempDirectory {
public:
  TempDirectory() {
    const auto temp = fs::canonical(fs::temp_directory_path());
    std::random_device random;
    do {
      path_ = temp / ("flop-config-test-" + std::to_string(random()));
    } while (!fs::create_directory(path_));
  }

  TempDirectory(const TempDirectory &) = delete;
  TempDirectory &operator=(const TempDirectory &) = delete;

  ~TempDirectory() {
    std::error_code error;
    fs::remove_all(path_, error);
    CHECK_FALSE(error);
    CHECK_FALSE(fs::exists(path_, error));
    CHECK_FALSE(error);
  }

  [[nodiscard]] const fs::path &path() const { return path_; }

private:
  fs::path path_;
};

} // namespace flop::test
