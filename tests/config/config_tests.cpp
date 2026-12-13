#include <cstddef>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <winioctl.h>
#endif

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "flop/config/body_catalog.hpp"
#include "flop/config/decode/save.hpp"
#include "flop/config/load.hpp"

namespace {

namespace fs = std::filesystem;
using namespace flop::config;
using Catch::Matchers::ContainsSubstring;

// creates a directory link that resolves to target. on Windows this is a directory junction,
// which needs no special privilege. elsewhere it is a directory symbolic link.
std::error_code create_directory_link(const fs::path &target, const fs::path &link) {
#ifdef _WIN32
  const fs::path absolute_target = fs::absolute(target);
  if (!CreateDirectoryW(link.c_str(), nullptr)) {
    return {static_cast<int>(GetLastError()), std::system_category()};
  }
  const HANDLE handle = CreateFileW(
      link.c_str(),
      GENERIC_WRITE,
      0,
      nullptr,
      OPEN_EXISTING,
      FILE_FLAG_BACKUP_SEMANTICS | FILE_FLAG_OPEN_REPARSE_POINT,
      nullptr
  );
  if (handle == INVALID_HANDLE_VALUE) {
    const std::error_code error(static_cast<int>(GetLastError()), std::system_category());
    RemoveDirectoryW(link.c_str());
    return error;
  }
  std::unique_ptr<void, decltype(&CloseHandle)> guard(handle, &CloseHandle);

  // a mount point reparse buffer holds the NT substitute name, then the display name, each
  // null-terminated
  const std::wstring print_name = absolute_target.wstring();
  const std::wstring substitute_name = L"\\??\\" + print_name;
  const auto name_bytes = [](const std::wstring &name) { return name.size() * sizeof(wchar_t); };
  // the mount point layout of REPARSE_DATA_BUFFER. the MinGW headers do not declare that type.
  struct MountPointReparseData {
    ULONG ReparseTag;
    USHORT ReparseDataLength;
    USHORT Reserved;
    USHORT SubstituteNameOffset;
    USHORT SubstituteNameLength;
    USHORT PrintNameOffset;
    USHORT PrintNameLength;
    WCHAR PathBuffer[1];
  };
  // the header before the mount point fields is the reparse tag and data length
  constexpr std::size_t HEADER_BYTES = offsetof(MountPointReparseData, SubstituteNameOffset);
  const std::size_t path_bytes =
      name_bytes(substitute_name) + sizeof(wchar_t) + name_bytes(print_name) + sizeof(wchar_t);
  std::vector<unsigned char> buffer(offsetof(MountPointReparseData, PathBuffer) + path_bytes);
  auto *data = reinterpret_cast<MountPointReparseData *>(buffer.data());
  data->ReparseTag = IO_REPARSE_TAG_MOUNT_POINT;
  data->ReparseDataLength = static_cast<USHORT>(buffer.size() - HEADER_BYTES);
  data->SubstituteNameOffset = 0;
  data->SubstituteNameLength = static_cast<USHORT>(name_bytes(substitute_name));
  data->PrintNameOffset = static_cast<USHORT>(data->SubstituteNameLength + sizeof(wchar_t));
  data->PrintNameLength = static_cast<USHORT>(name_bytes(print_name));
  std::memcpy(
      data->PathBuffer, substitute_name.c_str(), name_bytes(substitute_name) + sizeof(wchar_t)
  );
  std::memcpy(
      data->PathBuffer + substitute_name.size() + 1,
      print_name.c_str(),
      name_bytes(print_name) + sizeof(wchar_t)
  );

  DWORD returned = 0;
  if (!DeviceIoControl(
          handle,
          FSCTL_SET_REPARSE_POINT,
          data,
          static_cast<DWORD>(buffer.size()),
          nullptr,
          0,
          &returned,
          nullptr
      )) {
    const std::error_code error(static_cast<int>(GetLastError()), std::system_category());
    guard.reset();
    RemoveDirectoryW(link.c_str());
    return error;
  }
  return {};
#else
  std::error_code error;
  fs::create_directory_symlink(target, link, error);
  return error;
#endif
}

struct TestConfig {
  std::string name;
  int count;
  AssetPath image;
};

struct OptionalConfig {
  std::optional<double> value;
  bool has_enabled;
};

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
  }

  [[nodiscard]] const fs::path &path() const { return path_; }

private:
  fs::path path_;
};

class WorkingDirectory {
public:
  explicit WorkingDirectory(const fs::path &path) : original_(fs::current_path()) {
    fs::current_path(path);
  }

  WorkingDirectory(const WorkingDirectory &) = delete;
  WorkingDirectory &operator=(const WorkingDirectory &) = delete;

  ~WorkingDirectory() {
    std::error_code error;
    fs::current_path(original_, error);
  }

private:
  fs::path original_;
};

void write_file(const fs::path &path, std::string_view contents) {
  fs::create_directories(path.parent_path());
  std::ofstream output(path, std::ios::binary);
  output << contents;
  output.close();
  REQUIRE(output.good());
}

} // namespace

namespace flop::config {

template <> struct ConfigDecoder<TestConfig> {
  static TestConfig decode(const ConfigView &document) {
    const auto display = document.required("display");
    return {
        document.required("name").as<std::string>(),
        document.required("count").as<int>(),
        display.required("image").asset_path(),
    };
  }
};

template <> struct ConfigDecoder<std::vector<std::string>> {
  static std::vector<std::string> decode(const ConfigView &document) {
    std::vector<std::string> result;
    for (const auto &item : document.sequence())
      result.push_back(item.as<std::string>());
    return result;
  }
};

template <> struct ConfigDecoder<std::map<std::string, int>> {
  static std::map<std::string, int> decode(const ConfigView &document) {
    std::map<std::string, int> result;
    for (const auto &entry : document.entries())
      result.emplace(entry.key, entry.value.as<int>());
    return result;
  }
};

template <> struct ConfigDecoder<OptionalConfig> {
  static OptionalConfig decode(const ConfigView &document) {
    const auto value = document.optional("value");
    return {
        value ? std::optional<double>(value->as<double>()) : std::nullopt, document.has("enabled")
    };
  }
};

} // namespace flop::config

TEST_CASE("Typed YAML loading returns owning mapping and sequence values") {
  const TempDirectory temp;
  const auto root = temp.path() / "assets";
  const auto texture = root / "parts" / "TestPart" / "Icon.png";
  write_file(texture, "test texture");
  write_file(
      root / "mapping.yaml",
      "name: Test Part\ncount: 3\ndisplay:\n  image: assets/parts/TestPart/Icon.png\n"
  );
  write_file(root / "sequence.yaml", "- Sun\n- Hamswell\n");
  write_file(root / "mapping_entries.yaml", "Sun: 1\nHamswell: 2\n");
  const AssetResolver resolver(root);

  const auto mapping = load_config<TestConfig>(resolver, AssetPath("assets/mapping.yaml"));
  CHECK(mapping.name == "Test Part");
  CHECK(mapping.count == 3);
  CHECK(mapping.image.address() == "assets/parts/TestPart/Icon.png");
  const auto resolved_image = resolver.resolve(mapping.image);
  CHECK(resolved_image.is_absolute());
  CHECK(fs::equivalent(resolved_image, texture));
  const auto sequence =
      load_config<std::vector<std::string>>(resolver, AssetPath("assets/sequence.yaml"));
  CHECK(sequence == std::vector<std::string>{"Sun", "Hamswell"});
  const auto entries =
      load_config<std::map<std::string, int>>(resolver, AssetPath("assets/mapping_entries.yaml"));
  CHECK(entries == std::map<std::string, int>{{"Sun", 1}, {"Hamswell", 2}});
}

TEST_CASE("Config views add sequence indices to conversion errors") {
  const TempDirectory temp;
  const AssetResolver resolver(temp.path());
  write_file(temp.path() / "bad_sequence.yaml", "- Sun\n- [not, scalar]\n");
  CHECK_THROWS_WITH(
      load_config<std::vector<std::string>>(resolver, AssetPath("assets/bad_sequence.yaml")),
      ContainsSubstring("[1]")
  );
}

TEST_CASE("Config views validate reusable scalar constraints at the source field") {
  const ConfigView root(
      YAML::Load("name: ''\nradius: -1\nvalid_name: Hamswell\nvalid_radius: 2\n"),
      "assets/values.yaml"
  );
  CHECK(root.required("valid_name").nonempty_string() == "Hamswell");
  CHECK(root.required("valid_radius").positive_double() == 2);
  CHECK_THROWS_WITH(
      root.required("name").nonempty_string(),
      ContainsSubstring("[name]") && ContainsSubstring("cannot be empty")
  );
  CHECK_THROWS_WITH(
      root.required("radius").positive_double(),
      ContainsSubstring("[radius]") && ContainsSubstring("must be positive")
  );
  CHECK_THROWS_WITH(
      root.required("valid_radius").checked_finite(std::numeric_limits<double>::infinity()),
      ContainsSubstring("[valid_radius]") && ContainsSubstring("finite after conversion")
  );
}

TEST_CASE("Config views distinguish absent optional fields and report their paths") {
  const TempDirectory temp;
  const AssetResolver resolver(temp.path());
  write_file(temp.path() / "absent.yaml", "enabled: true\n");
  write_file(temp.path() / "present.yaml", "value: 2.5\n");
  write_file(temp.path() / "null_optional.yaml", "value: null\n");
  const auto absent = load_config<OptionalConfig>(resolver, AssetPath("assets/absent.yaml"));
  CHECK_FALSE(absent.value.has_value());
  CHECK(absent.has_enabled);
  const auto present = load_config<OptionalConfig>(resolver, AssetPath("assets/present.yaml"));
  REQUIRE(present.value.has_value());
  CHECK(*present.value == 2.5);
  CHECK_FALSE(present.has_enabled);
  CHECK_THROWS_WITH(
      load_config<OptionalConfig>(resolver, AssetPath("assets/null_optional.yaml")),
      ContainsSubstring("[value]") && ContainsSubstring("cannot be null")
  );
}

TEST_CASE("Config errors identify the document and field location") {
  const TempDirectory temp;
  const AssetResolver resolver(temp.path());

  write_file(temp.path() / "bad.yaml", "name: [1, 2\n");
  CHECK_THROWS_AS(load_config<TestConfig>(resolver, AssetPath("assets/bad.yaml")), ConfigError);
  CHECK_THROWS_WITH(
      load_config<TestConfig>(resolver, AssetPath("assets/bad.yaml")),
      ContainsSubstring("assets/bad.yaml:")
  );

  write_file(temp.path() / "missing.yaml", "name: Test\ncount: 3\ndisplay: {}\n");
  CHECK_THROWS_WITH(
      load_config<TestConfig>(resolver, AssetPath("assets/missing.yaml")),
      ContainsSubstring("assets/missing.yaml:3:10 [display.image]") &&
          ContainsSubstring("Missing required field")
  );

  write_file(
      temp.path() / "wrong.yaml", "name: Test\ncount: [1, 2]\ndisplay:\n  image: assets/Icon.png\n"
  );
  CHECK_THROWS_WITH(
      load_config<TestConfig>(resolver, AssetPath("assets/wrong.yaml")),
      ContainsSubstring("assets/wrong.yaml:2:8 [count]")
  );

  write_file(
      temp.path() / "invalid_address.yaml",
      "name: Test\ncount: 3\ndisplay:\n  image: assets/../Icon.png\n"
  );
  CHECK_THROWS_WITH(
      load_config<TestConfig>(resolver, AssetPath("assets/invalid_address.yaml")),
      ContainsSubstring("assets/invalid_address.yaml:4:10 [display.image]") &&
          ContainsSubstring("Invalid asset address")
  );

  write_file(temp.path() / "multiple.yaml", "---\n- first\n---\n- second\n");
  write_file(temp.path() / "empty.yaml", "# no document\n");
  for (const auto path : {"assets/multiple.yaml", "assets/empty.yaml"}) {
    CHECK_THROWS_WITH(
        load_config<std::vector<std::string>>(resolver, AssetPath(path)),
        ContainsSubstring(path) && ContainsSubstring("Expected exactly one YAML document")
    );
  }
  CHECK_THROWS_AS(load_config<TestConfig>(resolver, AssetPath("assets/absent.yaml")), ConfigError);
  CHECK_THROWS_WITH(
      load_config<TestConfig>(resolver, AssetPath("assets/absent.yaml")),
      ContainsSubstring("assets/absent.yaml")
  );
}

TEST_CASE("Config validation rejects duplicate keys, null values, and nonfinite numbers") {
  const TempDirectory temp;
  const AssetResolver resolver(temp.path());
  write_file(
      temp.path() / "duplicate.yaml",
      "name: First\ncount: 100\ncount: 300\ndisplay:\n  image: assets/Icon.png\n"
  );
  try {
    (void)load_config<TestConfig>(resolver, AssetPath("assets/duplicate.yaml"));
    FAIL("expected duplicate error");
  } catch (const ConfigError &error) {
    CHECK(error.address() == "assets/duplicate.yaml");
    CHECK(error.key_path() == "count");
    CHECK(error.source_location().line == 2);
  }
  write_file(
      temp.path() / "null.yaml", "name: null\ncount: 1\ndisplay:\n  image: assets/Icon.png\n"
  );
  CHECK_THROWS_WITH(
      load_config<TestConfig>(resolver, AssetPath("assets/null.yaml")),
      ContainsSubstring("[name]") && ContainsSubstring("cannot be null")
  );
}

namespace {
struct ReferenceConfig {
  AssetReference image;
};
} // namespace
namespace flop::config {
template <> struct ConfigDecoder<ReferenceConfig> {
  static ReferenceConfig decode(const ConfigView &document) {
    return {document.required("display").required("image").node_reference()};
  }
};
} // namespace flop::config

TEST_CASE("Deferred asset references retain their source field") {
  const TempDirectory temp;
  const AssetResolver resolver(temp.path());
  write_file(temp.path() / "reference.yaml", "display:\n  image: assets/Absent.png\n");
  const auto config = load_config<ReferenceConfig>(resolver, AssetPath("assets/reference.yaml"));
  try {
    (void)config.image.resolve(resolver);
    FAIL("expected missing asset error");
  } catch (const ConfigError &error) {
    CHECK(error.address() == "assets/reference.yaml");
    CHECK(error.key_path() == "display.image");
    CHECK(error.what() != std::string{});
  }
}

TEST_CASE("Asset addresses reject traversal and use exact case for each component") {
  for (const auto path : {
           "assets",
           "assets/",
           "Assets/config.yaml",
           "config.yaml",
           "/assets/config.yaml",
           "C:/assets/config.yaml",
           "assets/C:/config.yaml",
           "assets/./config.yaml",
           "assets/a/../config.yaml",
           "assets//config.yaml",
           "assets/config.yaml/",
           "assets/a\\config.yaml",
       }) {
    CAPTURE(path);
    CHECK_THROWS_AS(AssetPath(path), std::invalid_argument);
  }
  CHECK_THROWS_AS(AssetPath(std::string_view("assets/a\0b", 10)), std::invalid_argument);

  const TempDirectory temp;
  const auto file = temp.path() / "Folder" / "Config.yaml";
  write_file(file, "- test\n");
  const AssetResolver resolver(temp.path());
  CHECK(fs::equivalent(resolver.resolve(AssetPath("assets/Folder/Config.yaml")), file));
  CHECK_THROWS_AS(resolver.resolve(AssetPath("assets/folder/Config.yaml")), AssetError);
  CHECK_THROWS_AS(resolver.resolve(AssetPath("assets/Folder/config.yaml")), AssetError);
  CHECK_THROWS_AS(resolver.resolve(AssetPath("assets/Folder")), AssetError);
}

TEST_CASE("Asset resolution rejects links outside the asset root") {
  const TempDirectory temp;
  const auto root = temp.path() / "assets";
  const auto outside = temp.path() / "assets-outside";
  fs::create_directory(root);
  write_file(outside / "config.yaml", "- outside\n");
  const std::error_code error = create_directory_link(outside, root / "External");
  if (error) {
    SKIP("Cannot create a directory link: " << error.message());
  }

  const AssetResolver resolver(root);
  CHECK_THROWS_WITH(
      resolver.resolve(AssetPath("assets/External/config.yaml")),
      ContainsSubstring("assets/External/config.yaml") &&
          ContainsSubstring("outside the asset root")
  );
}

TEST_CASE("Body catalog reads only the same-name YAML in each immediate folder") {
  const TempDirectory temp;
  const auto bodies = temp.path() / "celestialbodies";
  constexpr std::string_view root = R"(
name: Root
radius: 1
surface_gravity: 1
day_length: 1
orbit: false
color: '#ffffff'
surface_material: {path: assets/surface.mat}
atmosphere: false
)";
  write_file(bodies / "Root" / "Root.yaml", root);
  write_file(bodies / "Root" / "Nested" / "Nested.yaml", "wrong: value\n");
  write_file(bodies / "Unrelated.yaml", "wrong: value\n");
  const AssetResolver resolver(temp.path());

  SECTION("load one physical and visual pair") {
    const auto catalog = load_body_catalog(resolver);
    REQUIRE(catalog.size() == 1);
    CHECK(catalog.front().physical.name == "Root");
    CHECK(catalog.front().physical.radius_meters == 1000);
    CHECK(catalog.front().visual.name == "Root");
    CHECK(catalog.front().visual.color == "#ffffff");
  }

  SECTION("identify a body folder missing its same-name file") {
    write_file(bodies / "Missing" / "Other.yaml", root);
    try {
      (void)load_body_catalog(resolver);
      FAIL("expected missing body configuration");
    } catch (const ConfigError &error) {
      CHECK(error.address() == "assets/celestialbodies/Missing/Missing.yaml");
    }
  }
}

TEST_CASE("Save loading reuses a referenced part type across craft") {
  const TempDirectory temp;
  const auto root = temp.path();
  write_file(root / "save.yaml", R"(
craft:
  - name: First
    orbit: {parent: Root, pos: {x: 1, y: 0}, vel: {x: 0, y: 1}, t0: 0}
    rotation: {angle: 0, momentum: 0}
    parts:
      - type: CustomTank
        id: tank-first
        name: Tank
        transform: {pos: {x: 0, y: 0}, rot: 0}
        attachments: []
        plugins: [{id: resources-first, definition: resources, amount: {Fuel: 2}}]
  - name: Second
    orbit: {parent: Root, pos: {x: 2, y: 0}, vel: {x: 0, y: 1}, t0: 0}
    rotation: {angle: 0, momentum: 0}
    parts:
      - type: CustomTank
        id: tank-second
        name: Tank
        transform: {pos: {x: 0, y: 0}, rot: 0}
        attachments: []
        plugins: [{id: resources-second, definition: resources, amount: {Fuel: 7}}]
)");
  write_file(root / "parts" / "Unused" / "Unused.yaml", "invalid: [\n");
  const AssetResolver resolver(root);
  const AssetPath save_path("assets/save.yaml");

  SECTION("use the same defaults with independent overrides") {
    write_file(root / "parts" / "CustomTank" / "CustomTank.yaml", R"(
name: Tank
mass: 1
crossfeed: true
attachment_nodes: []
plugins: [{id: resources, type: ResourceContainerPlugin, max_amount: {Fuel: 10}, amount: {Fuel: 1}}]
)");
    const auto saved = load_save(resolver, save_path);
    REQUIRE(saved.part_types.size() == 1);
    CHECK(saved.part_types.front().type_id == "CustomTank");
    REQUIRE(saved.crafts.size() == 2);

    const auto resource = [](const auto &plugins) -> const flop::craft::plugin::ResourceConfig & {
      REQUIRE(plugins.size() == 1);
      return std::get<flop::craft::plugin::ResourceConfig>(plugins.front().values);
    };
    const auto &defaults = resource(saved.part_types.front().plugins);
    const auto &first = resource(saved.crafts[0].parts.at(0).plugins);
    const auto &second = resource(saved.crafts[1].parts.at(0).plugins);
    CHECK(defaults.amount_units.at("Fuel") == 1);
    CHECK(first.max_amount_units.at("Fuel") == 10);
    CHECK(second.max_amount_units.at("Fuel") == 10);
    CHECK(first.amount_units.at("Fuel") == 2);
    CHECK(second.amount_units.at("Fuel") == 7);
  }

  SECTION("report the missing definition at its asset address") {
    try {
      (void)load_save(resolver, save_path);
      FAIL("expected missing part definition");
    } catch (const ConfigError &error) {
      CHECK(error.address() == "assets/parts/CustomTank/CustomTank.yaml");
    }
  }
}

TEST_CASE("Asset startup selects an explicit or bundled root independently of working directory") {
  const TempDirectory temp;
  const auto application_base = temp.path() / "application";
  const auto bundled = application_base / "assets" / "choice.yaml";
  const auto override_root = temp.path() / "override";
  const auto overridden = override_root / "choice.yaml";
  write_file(bundled, "- bundled\n");
  write_file(overridden, "- explicit\n");
  write_file(application_base / "assets" / "bundled_only.yaml", "- bundled\n");
  const auto unrelated = temp.path() / "unrelated";
  fs::create_directory(unrelated);
  const WorkingDirectory working_directory(unrelated);

  const AssetPath address("assets/choice.yaml");
  CHECK(fs::equivalent(AssetResolver::from_startup(application_base).resolve(address), bundled));
  const auto explicit_resolver = AssetResolver::from_startup(application_base, override_root);
  CHECK(fs::equivalent(explicit_resolver.resolve(address), overridden));
  CHECK_THROWS_AS(explicit_resolver.resolve(AssetPath("assets/bundled_only.yaml")), AssetError);
  CHECK_THROWS_AS(
      AssetResolver::from_startup(application_base, temp.path() / "missing"), AssetError
  );
  CHECK_THROWS_AS(AssetResolver::from_startup(fs::path{}), AssetError);
}
