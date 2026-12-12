#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "flop/platform/input_event.hpp"
#include "flop/view/font7x9.hpp"
#include "flop/view/map_viewport.hpp"
#include "flop/view/ui_grid.hpp"

namespace flop::view {

[[nodiscard]] inline std::optional<UiGrid> map_ui_grid(const MapViewport &viewport) {
  const auto &destination = viewport.destination;
  return UiGrid::make(
      {destination.width, destination.height}, {double(destination.x), double(destination.y)}
  );
}

struct ContextMenuRow {
  std::string text;
  platform::InputKey shortcut;
  bool enabled{true};
};

struct ContextMenuLayout {
  static constexpr int padding_x = 4;
  static constexpr int padding_y = 1;

  PixelRect bounds{};
  std::vector<font7x9::Layout> rows;

  [[nodiscard]] std::optional<std::size_t> row_at(Vec2d texels) const {
    const auto [x, y, width, height] = bounds;
    if (!(texels.x >= x && texels.x < x + width && texels.y >= y && texels.y < y + height))
      return {};
    double bottom = y;
    for (std::size_t row = 0; row < rows.size(); ++row) {
      bottom += rows[row].extent.y + 2 * padding_y;
      if (texels.y < bottom) return row;
    }
    return {};
  }
};

[[nodiscard]] inline std::optional<Vec2d> context_menu_label_anchor(
    std::span<const PresentedMapLabel> labels, const MapLabelId &id
) {
  const auto found = std::ranges::find(labels, id, &PresentedMapLabel::id);
  return found == labels.end() ? std::nullopt : found->drawable_anchor;
}

struct ContextMenu {
  Vec2d drawable_offset;
  std::vector<ContextMenuRow> rows;
  std::optional<MapLabelId> label{};
  std::optional<Vec2d> map_position_meters{};

  [[nodiscard]] ContextMenu projected(
      const MapViewport &viewport, const OrthographicProjection &projection, Vec2d camera_position
  ) const {
    auto menu = *this;
    if (map_position_meters) {
      const auto anchor = viewport.to_drawable_unclipped(
          projection.project(*map_position_meters - camera_position)
      );
      if (anchor) menu.drawable_offset += *anchor;
      else menu.rows.clear();
      menu.map_position_meters.reset();
    }
    return menu;
  }

  [[nodiscard]] std::optional<ContextMenuLayout> layout(
      const UiGrid &grid, std::span<const PresentedMapLabel> labels = {}
  ) const {
    const auto label_anchor = label ? context_menu_label_anchor(labels, *label) : Vec2d{};
    if (!label_anchor || rows.empty()) return {};
    const int available_width = grid.extent.width - 2 * ContextMenuLayout::padding_x;
    ContextMenuLayout result;
    int width = 0;
    int height = 0;
    for (const auto &row : rows) {
      auto run = font7x9::layout(row.text);
      if (run.extent.x > available_width) {
        // Preserve whole words when the minimap is too narrow for one line.
        auto wrapped = row.text;
        std::size_t line_start = 0;
        for (auto space = wrapped.find(' '); space != std::string::npos;) {
          const auto next = wrapped.find(' ', space + 1);
          const auto line = std::string_view{wrapped}.substr(line_start, next - line_start);
          if (font7x9::layout(line).extent.x > available_width) {
            wrapped[space] = '\n';
            line_start = space + 1;
          }
          space = next;
        }
        run = font7x9::layout(wrapped);
        if (run.extent.x > available_width) return {};
      }
      width = std::max(width, static_cast<int>(run.extent.x));
      height += static_cast<int>(run.extent.y) + 2 * ContextMenuLayout::padding_y;
      result.rows.push_back(std::move(run));
    }
    width += 2 * ContextMenuLayout::padding_x;
    if (height > grid.extent.height) return {};
    const auto anchor = grid.to_ui(*label_anchor + drawable_offset);
    result.bounds = {
        static_cast<int>(std::clamp(std::floor(anchor.x), 0.0, double(grid.extent.width - width))),
        static_cast<int>(
            std::clamp(std::floor(anchor.y), 0.0, double(grid.extent.height - height))
        ),
        width,
        height
    };
    return result;
  }
};

} // namespace flop::view
