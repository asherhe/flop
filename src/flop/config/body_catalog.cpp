#include "flop/config/body_catalog.hpp"

#include <algorithm>

#include "flop/config/decode/body.hpp"
#include "flop/config/decode/body_visual.hpp"
#include "flop/config/load.hpp"

namespace flop::config {

template <> struct ConfigDecoder<BodyDefinition> {
  [[nodiscard]] static BodyDefinition decode(const ConfigView &document) {
    return {
        ConfigDecoder<world::BodyConfig>::decode(document),
        ConfigDecoder<BodyVisualConfig>::decode(document),
    };
  }
};

std::vector<BodyDefinition> load_body_catalog(const AssetResolver &resolver) {
  const auto folders = resolver.list_subdirectories(AssetPath("assets/celestialbodies"));
  std::vector<BodyDefinition> bodies;
  bodies.reserve(folders.size());
  for (const auto &folder : folders) {
    const auto &address = folder.address();
    const auto name = address.substr(address.rfind('/') + 1);
    bodies.push_back(
        load_config<BodyDefinition>(resolver, AssetPath(address + "/" + name + ".yaml"))
    );
  }
  std::ranges::stable_partition(bodies, [](const BodyDefinition &body) {
    return !body.physical.orbit;
  });
  return bodies;
}

} // namespace flop::config
