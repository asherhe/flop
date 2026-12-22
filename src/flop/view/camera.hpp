#pragma once

#include <cstdint>
#include <optional>
#include <utility>

#include "flop/platform/frame_input.hpp"
#include "flop/view/focus.hpp"
#include "flop/view/orthographic_projection.hpp"
#include "flop/world/universe.hpp"

namespace flop::view {

enum class ViewMode : std::uint8_t { flight, map };

namespace camera {

// A focus can be a craft or a body. Its position is relative to an orbital origin.
struct FocusState {
  orbit::OriginId origin_id;
  Vec2d position;
  Vec2d velocity{};
};
FocusState focus_position(const world::Universe &world, const Focus &focus);

enum class Reference { free, surface, craft };

[[nodiscard]] bool available(Reference reference, ViewMode view);

struct Tween {
  double start_angle_rad;
  double target_angle_rad;
  double elapsed_sec{};
};

struct State {
  explicit State(Focus anchor = {}) : anchor_(std::move(anchor)) {}
  State(State &&) noexcept = default;
  State &operator=(State &&) noexcept = default;

  [[nodiscard]] const Focus &anchor() const { return anchor_; }
  [[nodiscard]] Reference reference() const { return reference_; }
  [[nodiscard]] std::optional<double> frozen_angle_rad() const { return frozen_angle_rad_; }
  [[nodiscard]] static double clamp_span(double span, ViewMode view);
  [[nodiscard]] Vec2d world_offset(const world::Universe &universe) const;

  void focus_on(const Focus &object);
  bool frame_focus(
      const Focus &object,
      const world::Universe &universe,
      ViewMode view,
      bool preserve_span = false
  );
  void advance_focus(double real_elapsed, const world::Universe &universe);
  void cycle_reference(ViewMode view, const world::Universe &universe);
  void convert_reference(Reference reference, const world::Universe &universe);

  // Update the flight presentation offset after the latest committed world tick.
  void advance_shake(const world::Universe &universe, Viewport drawable, double real_elapsed);
  [[nodiscard]] Vec2d shake_offset_pixels() const noexcept { return shake_offset_pixels_; }

  // offset in the reference axes as they stood when this offset was stored
  Vec2d offset{};
  double lens_span_meters{14.4};
  double orientation_rad{};

  void update(
      const platform::CameraInput &input,
      Viewport logical,
      Viewport drawable,
      ViewMode view,
      const world::Universe &universe
  );

  // return the picked position relative to the focus, in meters
  [[nodiscard]] std::optional<Vec2d> pick(
      Vec2d pixels, Viewport logical, Viewport drawable, const world::Universe &universe
  ) const;
  [[nodiscard]] OrthographicProjection projection(Viewport drawable) const;
  [[nodiscard]] Vec2d offset_to_sun(const world::Universe &universe) const;

private:
  struct FocusTween {
    Vec2d start_offset;
    double start_span_meters;
    double target_span_meters;
    double elapsed_sec{};
  };

  Vec2d shake_offset_pixels_{};
  double shake_time_sec_{};
  Focus anchor_;
  Reference reference_{Reference::free};
  double offset_axes_at_epoch_rad_{};
  bool angle_transition_pending_{};
  std::optional<Tween> angle_tween_;
  std::optional<double> frozen_angle_rad_;
  bool angle_unfreezing_{};

  void advance_angle(double real_elapsed, const world::Universe &universe);
  std::optional<FocusTween> focus_tween_;
};

} // namespace camera
} // namespace flop::view
