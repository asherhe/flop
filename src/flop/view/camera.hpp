#pragma once

#include <optional>
#include <utility>

#include "flop/platform/frame_input.hpp"
#include "flop/view/focus.hpp"
#include "flop/view/orthographic_projection.hpp"
#include "flop/world/universe.hpp"

namespace flop::view::camera {

// A focus can be a craft or a body. Its position is relative to an orbital origin.
struct FocusState {
  orbit::OriginId origin_id;
  Vec2d position;
  Vec2d velocity{};
};
FocusState focus_position(const world::Universe &world, const Focus &focus);

enum class CameraZoom { flight, map };
struct State {
  explicit State(Focus anchor = {}, CameraZoom zoom = CameraZoom::flight) :
      anchor_(std::move(anchor)), zoom_(zoom) {}
  State(State &&) noexcept = default;
  State &operator=(State &&) noexcept = default;

  [[nodiscard]] const Focus &anchor() const { return anchor_; }
  [[nodiscard]] double clamp_span(double span) const;

  void focus_on(const Focus &object) {
    anchor_ = object;
    position_meters = {};
    focus_tween_.reset();
  }

  bool frame_focus(
      const Focus &object,
      const world::Universe &universe,
      Viewport viewport,
      bool preserve_span = false
  );
  void advance_focus(double real_elapsed);
  // Update the flight presentation offset after the latest committed world tick.
  void advance_shake(const world::Universe &universe, Viewport drawable, double real_elapsed);
  [[nodiscard]] Vec2d shake_offset_pixels() const noexcept { return shake_offset_pixels_; }

  Vec2d position_meters{};
  double lens_span_meters{14.4};
  double orientation_rad{};

  // input uses logical pixels; the viewport uses drawable pixels
  void update(
      const platform::CameraInput &input,
      int logical_width,
      int logical_height,
      int pixel_width,
      int pixel_height
  );

  // return the picked position relative to the focus, in metres
  [[nodiscard]] std::optional<Vec2d> pick(Vec2d pixels, Viewport logical, Viewport drawable) const;
  [[nodiscard]] OrthographicProjection projection(Viewport drawable) const;
  [[nodiscard]] Vec2d offset_to_sun(const world::Universe &universe) const;

private:
  struct FocusTween {
    Vec2d start_position_meters;
    double start_span_meters;
    double target_span_meters;
    double elapsed_sec{};
  };

  Vec2d shake_offset_pixels_{};
  double shake_time_sec_{};
  Focus anchor_;
  CameraZoom zoom_;
  std::optional<FocusTween> focus_tween_;
};

} // namespace flop::view::camera
