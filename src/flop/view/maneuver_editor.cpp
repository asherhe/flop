#include "flop/view/maneuver_editor.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <exception>
#include <format>
#include <limits>
#include <utility>

#include "flop/view/font7x9.hpp"
#include "flop/world/universe.hpp"

namespace flop::view {
namespace {

using enum ManeuverField;

constexpr std::array time_steps{1.0, 10.0, 60.0, 600.0, 3600.0, 86400.0};
constexpr std::array delta_v_steps{0.1, 1.0, 5.0, 10.0, 50.0, 100.0, 500.0, 1000.0};
constexpr std::array fields{time, prograde, radial};
constexpr std::size_t input_limit = 32;

bool numeric(ManeuverField field) {
  return std::ranges::find(fields, field) != fields.end();
}

double floor_delta_v(double value, double projection_scale = 0) {
  const double cents = value * 100;
  if (!std::isfinite(cents)) return value;
  const double nearest = std::round(cents);
  // Projection onto either axis can leave a residual proportional to the whole vector.
  const double scale = std::max({1.0, std::abs(cents), projection_scale * 100});
  const double tolerance = 8 * std::numeric_limits<double>::epsilon() * scale;
  const double result = std::abs(cents - nearest) <= tolerance ? nearest : std::floor(cents);
  return result == 0 ? 0.0 : result / 100;
}

double value_at(ManeuverField field, const app::ManeuverNode &node) {
  if (field == time) return node.site.ut_sec;
  const auto components = node.components();
  return floor_delta_v(
      field == prograde ? components.x : components.y,
      std::max(std::abs(components.x), std::abs(components.y))
  );
}

std::optional<double> parse(std::string_view text) {
  if (text.starts_with('+')) text.remove_prefix(1);
  if (text.empty()) return {};
  double value;
  const auto end = text.data() + text.size();
  const auto result = std::from_chars(text.data(), end, value);
  if (result.ec != std::errc{} || result.ptr != end || !std::isfinite(value)) return {};
  return value;
}

double period_of(const orbit::OrbitState &source, const world::Universe &universe) {
  const auto mu = universe.reference_frames().frame(source.frame_id).gravitational_parameter;
  return orbit::geometry(mu, source).period;
}

bool contains(PixelRect rect, Vec2d point) {
  return point.x >= rect.x && point.x < rect.x + rect.width && point.y >= rect.y &&
         point.y < rect.y + rect.height;
}

} // namespace

void ManeuverEditor::select(std::optional<app::ManeuverId> node) {
  if (node == node_) return;
  node_ = node;
  cancel_input();
  clear_time_request();
}

void ManeuverEditor::cancel_input() {
  edit_.reset();
  pressed_.reset();
  wheel_field_.reset();
  wheel_remainder_ = 0;
}

void ManeuverEditor::clear_time_request() {
  pending_.reset();
  status_.clear();
}

void ManeuverEditor::begin(ManeuverField field, const app::ManeuverNode &node) {
  const double value = field == time && pending_ ? pending_->ut : value_at(field, node);
  std::array<char, input_limit> buffer{};
  const auto result = std::to_chars(buffer.data(), buffer.data() + buffer.size(), value);
  std::string text(buffer.data(), result.ptr);
  const auto size = text.size();
  edit_ = Edit{field, std::move(text), size, true};
}

bool ManeuverEditor::apply(
    ManeuverField field,
    double value,
    app::ManeuverNode &node,
    const world::Universe &universe,
    std::optional<orbit::OrbitState> source
) {
  if (!std::isfinite(value)) {
    status_ = "Enter a finite number";
    return false;
  }
  if (field == time) {
    if (value < universe.ut_sec() && value != node.site.ut_sec) {
      status_ = "That time has passed";
      return false;
    }
    clear_time_request();
    if (value != node.site.ut_sec) {
      pending_ = TimeRequest{value, std::move(source)};
      status_ = "Checking forecast";
    }
    return true;
  }
  auto components = node.components();
  if (field == prograde) components.x = floor_delta_v(value);
  else components.y = floor_delta_v(value);
  if (!node.set_components(components)) {
    status_ = "Direction unavailable";
    return false;
  }
  if (!pending_) status_.clear();
  return true;
}

void ManeuverEditor::step(
    ManeuverField field,
    int steps,
    app::ManeuverNode &node,
    const world::Universe &universe,
    const std::optional<orbit::OrbitState> &source
) {
  const auto change_step = [steps](std::size_t current, std::size_t size) {
    return static_cast<std::size_t>(
        std::clamp(static_cast<int>(current) + steps, 0, static_cast<int>(size) - 1)
    );
  };
  switch (field) {
  case time_step: time_step_ = change_step(time_step_, time_steps.size()); return;
  case delta_v_step: delta_v_step_ = change_step(delta_v_step_, delta_v_steps.size()); return;
  case orbit:
    if (source) {
      const auto period = period_of(*source, universe);
      if (std::isfinite(period))
        (void)apply(time, node.site.ut_sec + period * steps, node, universe, source);
    }
    return;
  case erase:
  case done: return;
  default: break;
  }
  const double base = field == time && pending_ ? pending_->ut : value_at(field, node);
  const double increment = field == time ? time_steps[time_step_] : delta_v_steps[delta_v_step_];
  (void)apply(field, base + steps * increment, node, universe);
}

bool ManeuverEditor::key(
    const platform::KeyInput &input, app::ManeuverNode &node, const world::Universe &universe
) {
  using platform::InputKey;
  if (!edit_) {
    if (input.pressed && !input.repeat && input.key == InputKey::tab) {
      begin(time, node);
      return true;
    }
    return false;
  }
  if (!input.pressed) return true;

  auto &edit = *edit_;
  switch (input.key) {
  case InputKey::escape:
    edit_.reset();
    if (!pending_) status_.clear();
    break;
  case InputKey::enter:
    if (const auto number = parse(edit.text)) {
      if (apply(edit.field, *number, node, universe)) edit_.reset();
    } else {
      status_ = "Enter a finite number";
    }
    break;
  case InputKey::tab: {
    const auto current = std::ranges::find(fields, edit.field) - fields.begin();
    begin(fields[(current + 1) % fields.size()], node);
    break;
  }
  case InputKey::home:
    edit.caret = 0;
    edit.replace = false;
    break;
  case InputKey::end:
    edit.caret = edit.text.size();
    edit.replace = false;
    break;
  case InputKey::left:
    if (edit.caret > 0) --edit.caret;
    edit.replace = false;
    break;
  case InputKey::right:
    if (edit.caret < edit.text.size()) ++edit.caret;
    edit.replace = false;
    break;
  case InputKey::backspace:
  case InputKey::delete_key:
    if (edit.replace) {
      edit.text.clear();
      edit.caret = 0;
      edit.replace = false;
    } else if (input.key == InputKey::backspace && edit.caret > 0) {
      edit.text.erase(--edit.caret, 1);
    } else if (input.key == InputKey::delete_key && edit.caret < edit.text.size()) {
      edit.text.erase(edit.caret, 1);
    }
    break;
  default: break;
  }
  return true;
}

void ManeuverEditor::text(std::string_view input) {
  auto &edit = *edit_;
  for (const char c : input) {
    if (std::string_view("0123456789-+.eE").find(c) == std::string_view::npos) continue;
    if (edit.replace) {
      edit.text.clear();
      edit.caret = 0;
      edit.replace = false;
    }
    if (edit.text.size() == input_limit) break;
    edit.text.insert(edit.caret++, 1, c);
  }
}

bool ManeuverEditor::route(
    const platform::InputEvent &event,
    const PresentedMap &map,
    app::ManeuverPlanner &planner,
    world::Universe &universe,
    const std::optional<orbit::OrbitState> &source
) {
  using namespace platform;
  if (!node_ || !map.maneuver.editor || map.maneuver.editor->node != *node_) return false;
  const auto &layout = *map.maneuver.editor;
  auto *node = planner.find(*node_);
  if (!node) return false;
  if (const auto *input = std::get_if<KeyInput>(&event)) return key(*input, *node, universe);
  if (const auto *input = std::get_if<TextInput>(&event); input && edit_) {
    text(input->text);
    return true;
  }

  const auto action_at = [&](Vec2d pixels) -> const ManeuverEditorControl * {
    const auto point = map.to_drawable(pixels);
    const auto control = std::ranges::find_if(layout.controls, [&](const auto &item) {
      return contains(item.rect, point);
    });
    return control == layout.controls.end() ? nullptr : &*control;
  };
  const auto over_panel = [&](Vec2d pixels) {
    const auto point = map.to_drawable(pixels);
    return contains(layout.panel, point) ||
           (layout.progress_panel && contains(*layout.progress_panel, point));
  };
  if (const auto *wheel = std::get_if<PointerWheel>(&event)) {
    const auto *control = action_at(wheel->pixels);
    if (control && control->enabled && control->step == 0 && control->field != erase &&
        control->field != done && std::isfinite(wheel->steps)) {
      if (wheel_field_ != control->field) wheel_remainder_ = 0;
      wheel_field_ = control->field;
      wheel_remainder_ += std::clamp(wheel->steps, -32.0, 32.0);
      const int steps = static_cast<int>(wheel_remainder_);
      wheel_remainder_ -= steps;
      if (steps != 0) {
        edit_.reset();
        step(control->field, steps, *node, universe, source);
      }
    } else {
      wheel_field_.reset();
      wheel_remainder_ = 0;
    }
    return over_panel(wheel->pixels);
  }
  if (const auto *edge = std::get_if<PointerEdge>(&event)) {
    if (edge->button != PointerButton::left) return over_panel(edge->pixels);
    const auto *control = action_at(edge->pixels);
    if (edge->pressed) {
      pressed_.reset();
      if (!control || !control->enabled) {
        edit_.reset();
      } else if (control->step == 0 && numeric(control->field)) {
        begin(control->field, *node);
      } else if (control->step != 0 || control->field == erase || control->field == done) {
        edit_.reset();
        pressed_ = std::pair{control->field, control->step};
      }
    } else if (pressed_) {
      const auto captured = std::exchange(pressed_, std::nullopt);
      if (control && control->enabled && captured == std::pair{control->field, control->step}) {
        if (control->field == done) {
          if (planner.finish_burn(node->id, universe)) select({});
        } else if (control->field == erase) {
          planner.erase(node->id);
          select({});
        } else {
          step(control->field, control->step, *node, universe, source);
        }
      }
      return true;
    }
    return over_panel(edge->pixels);
  }
  if (const auto *motion = std::get_if<PointerMotion>(&event))
    return pressed_ || over_panel(motion->pixels);
  return false;
}

std::optional<double> ManeuverEditor::requested_time() const {
  if (pending_) return pending_->ut;
  return {};
}

void ManeuverEditor::update(
    app::ManeuverNode &node,
    app::ManeuverNeighbors neighbors,
    world::Universe &universe,
    const orbit::OrbitPatchSegments *incoming,
    bool forecast_progress
) {
  if (node_ != node.id) return;
  if (node.execution) {
    edit_.reset();
    clear_time_request();
    return;
  }
  if (!pending_) return;
  const auto fail = [&](std::string_view status) {
    pending_.reset();
    status_ = status;
  };
  const auto ut = pending_->ut;
  if (ut < universe.ut_sec()) {
    fail("That time has passed");
    return;
  }
  if (!neighbors.allows(ut)) {
    fail("Time crosses another maneuver");
    return;
  }
  try {
    std::optional<app::ManeuverSite> site;
    if (neighbors.previous) {
      if (const auto *patch = incoming ? incoming->patch_at(ut) : nullptr) {
        if (const auto sample =
                incoming->sample_at(ut, patch->orbit.frame_id, universe.reference_frames()))
          site = app::ManeuverSite{ut, sample->native_frame_id, sample->state};
      }
    } else {
      const auto *craft = universe.find_craft(node.craft);
      if (!craft) {
        fail("Craft unavailable");
        return;
      }
      const auto before = craft->forecast().forecast_revision;
      const auto *forecast = app::request_maneuver_coverage(universe, node.craft, ut);
      site = app::verified_maneuver_site(universe, node.craft, ut);
      incoming = forecast ? &forecast->segments : nullptr;
      forecast_progress =
          forecast && incoming->endpoint_resolved && forecast->forecast_revision != before;
    }
    if (site) {
      const auto *patch = incoming ? incoming->patch_at(ut) : nullptr;
      if (pending_->source && (!patch || patch->orbit != *pending_->source)) {
        fail("Orbit ends before that time");
      } else if (!node.move_to(*site)) {
        fail("Direction unavailable");
      } else {
        clear_time_request();
      }
    } else if (!forecast_progress) {
      fail("Forecast unavailable");
    }
  } catch (const std::exception &) {
    fail("Forecast unavailable");
  }
}

std::optional<ManeuverEditorLayout> ManeuverEditor::layout(
    const app::ManeuverNode &node,
    app::ManeuverNeighbors neighbors,
    const world::Universe &universe,
    Viewport drawable,
    const std::optional<orbit::OrbitState> &source,
    std::string_view forecast_status
) const {
  constexpr int margin = 12;
  constexpr int width = 476;
  constexpr int height = 248;
  constexpr int row_height = 30;
  constexpr int button = 30;
  constexpr int row_gap = 4;
  constexpr int label_width = 198;
  const int fitted_width = std::min(width, drawable.width - 2 * margin);
  if (fitted_width < 350 || drawable.height < height + 2 * margin) return {};

  ManeuverEditorLayout result{
      node.id, {margin, drawable.height - height - margin, fitted_width, height}
  };
  const int left = result.panel.x + margin;
  const int right = result.panel.x + fitted_width - margin;
  int y = result.panel.y + margin;
  const auto fitted_text = [](std::string text, int pixels) {
    while (!text.empty() && font7x9::layout(text).extent.x * 2 > pixels) {
      auto end = text.size() - 1;
      while (end > 0 && (static_cast<unsigned char>(text[end]) & 0xc0) == 0x80)
        --end;
      text.resize(end);
    }
    return text;
  };
  const auto row = [&](ManeuverField field, std::string title, std::string text) {
    result.labels.push_back({{double(left), double(y)}, std::move(title)});
    const int field_x = left + label_width;
    const int field_width = right - field_x - 2 * (button + row_gap);
    const PixelRect rect{field_x, y, field_width, row_height};
    std::optional<std::size_t> caret;
    if (edit_ && edit_->field == field) {
      const auto capacity = static_cast<std::size_t>(std::max(1, (field_width - 14) / 16));
      const auto start = edit_->caret > capacity ? edit_->caret - capacity : 0;
      text = edit_->text.substr(start, capacity);
      caret = edit_->caret - start;
    } else {
      text = fitted_text(std::move(text), field_width - 12);
    }
    const bool enabled = !node.execution;
    result.controls.push_back({field, 0, rect, std::move(text), enabled, caret});
    result.controls.push_back(
        {field, -1, {right - 2 * button - row_gap, y, button, row_height}, "-", enabled}
    );
    result.controls.push_back({field, 1, {right - button, y, button, row_height}, "+", enabled});
    y += row_height + row_gap;
  };

  row(time, "UT (s)", std::format("{:.10g}", pending_ ? pending_->ut : node.site.ut_sec));
  row(prograde,
      std::format("Prograde {}", font7x9::meters_per_second),
      std::format("{:+.2f}", value_at(prograde, node)));
  row(radial,
      std::format("Radial {}", font7x9::meters_per_second),
      std::format("{:+.2f}", value_at(radial, node)));
  row(time_step, "Time step", std::format("{:g} s", time_steps[time_step_]));
  row(delta_v_step,
      std::format("{} step", font7x9::delta_v),
      std::format("{:g} {}", delta_v_steps[delta_v_step_], font7x9::meters_per_second));

  constexpr std::string_view previous_orbit = "-1 orbit";
  constexpr std::string_view next_orbit = "+1 orbit";
  constexpr int orbit_horizontal_padding = 8;
  constexpr int orbit_width =
      previous_orbit.size() * font7x9::advance * 2 + 2 * orbit_horizontal_padding;
  constexpr int delete_width = 112;
  if (source && !node.execution) {
    const auto period = period_of(*source, universe);
    if (std::isfinite(period) && right - left >= 2 * (orbit_width + row_gap) + delete_width) {
      result.controls.push_back(
          {orbit,
           -1,
           {left, y, orbit_width, row_height},
           std::string(previous_orbit),
           node.site.ut_sec - period >= universe.ut_sec() &&
               neighbors.allows(node.site.ut_sec - period)}
      );
      result.controls.push_back(
          {orbit,
           1,
           {left + orbit_width + row_gap, y, orbit_width, row_height},
           std::string(next_orbit),
           neighbors.allows(node.site.ut_sec + period)}
      );
    }
  }
  result.controls.push_back(
      {node.execution ? done : erase,
       0,
       {right - delete_width, y, delete_width, row_height},
       node.execution ? "Done" : "Delete",
       true,
       {},
       node.execution || node.site.ut_sec < universe.ut_sec() || node.burn_satisfied()}
  );
  const auto status = status_.empty() ? forecast_status : std::string_view{status_};
  if (!status.empty()) {
    result.labels.push_back(
        {{double(left), double(y + row_height + row_gap)}, std::string{status}}
    );
  }

  constexpr int progress_width = 340;
  constexpr int progress_height = 88;
  if (right + 3 * margin + progress_width <= drawable.width) {
    result.progress_panel = PixelRect{
        right + 2 * margin,
        drawable.height - progress_height - margin,
        progress_width,
        progress_height
    };
  } else if (result.panel.y >= progress_height + 2 * margin) {
    result.progress_panel = PixelRect{
        margin, result.panel.y - progress_height - margin, progress_width, progress_height
    };
  }
  if (result.progress_panel) {
    const auto panel = *result.progress_panel;
    const auto remaining = node.remaining_delta_v();
    const auto *craft = universe.find_craft(node.craft);
    const auto duration = craft ? app::estimate_burn_duration(*craft, remaining) : std::nullopt;
    const auto start = node.execution ? node.execution->window.start_ut
                                      : node.site.ut_sec - 0.5 * duration.value_or(0);
    const auto row = [&](int offset, std::string text) {
      result.labels.push_back(
          {{double(panel.x + margin), double(panel.y + offset)},
           fitted_text(std::move(text), panel.width - 2 * margin)}
      );
    };
    row(8, std::format("Left {:.2f} {}", remaining.length(), font7x9::meters_per_second));
    if (node.execution) {
      const auto &window = node.execution->window;
      if (node.burn_satisfied()) row(34, "Waiting for thrust to stop");
      else if (universe.ut_sec() > window.end_ut && !window.covers_time(universe.ut_sec()))
        row(34, "Burn window passed");
      else row(34, "Forecast locked");
    } else {
      row(34, duration ? std::format("Burn time {:.1f} s", *duration) : "Burn time unavailable");
      if (duration) {
        const auto countdown = start - universe.ut_sec();
        row(60,
            countdown >= 0 ? std::format("Start in {:.1f} s", countdown)
                           : std::format("Start {:.1f} s ago", -countdown));
      }
    }
  }
  return result;
}

} // namespace flop::view
