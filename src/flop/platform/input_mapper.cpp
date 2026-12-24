#include "flop/platform/input_mapper.hpp"

#include <optional>
#include <utility>

#include <SDL3/SDL.h>

namespace flop::platform {
namespace {

std::optional<InputKey> input_key(SDL_Keycode key) {
  switch (key) {
  case SDLK_LSHIFT: return InputKey::left_shift;
  case SDLK_LCTRL: return InputKey::left_ctrl;
  case SDLK_A: return InputKey::a;
  case SDLK_D: return InputKey::d;
  case SDLK_E: return InputKey::e;
  case SDLK_F: return InputKey::f;
  case SDLK_G: return InputKey::g;
  case SDLK_M: return InputKey::m;
  case SDLK_N: return InputKey::n;
  case SDLK_P: return InputKey::p;
  case SDLK_S: return InputKey::s;
  case SDLK_T: return InputKey::t;
  case SDLK_V: return InputKey::v;
  case SDLK_W: return InputKey::w;
  case SDLK_X: return InputKey::x;
  case SDLK_Z: return InputKey::z;
  case SDLK_COMMA: return InputKey::comma;
  case SDLK_PERIOD: return InputKey::period;
  case SDLK_SLASH: return InputKey::slash;
  case SDLK_LEFTBRACKET: return InputKey::left_bracket;
  case SDLK_RIGHTBRACKET: return InputKey::right_bracket;
  case SDLK_BACKSLASH: return InputKey::backslash;
  case SDLK_ESCAPE: return InputKey::escape;
  case SDLK_RETURN:
  case SDLK_KP_ENTER: return InputKey::enter;
  case SDLK_TAB: return InputKey::tab;
  case SDLK_SPACE: return InputKey::space;
  case SDLK_BACKSPACE: return InputKey::backspace;
  case SDLK_DELETE: return InputKey::delete_key;
  case SDLK_LEFT: return InputKey::left;
  case SDLK_RIGHT: return InputKey::right;
  case SDLK_UP: return InputKey::up;
  case SDLK_DOWN: return InputKey::down;
  case SDLK_HOME: return InputKey::home;
  case SDLK_END: return InputKey::end;
  default: return std::nullopt;
  }
}

std::optional<PointerButton> pointer_button(Uint8 button) {
  switch (button) {
  case SDL_BUTTON_LEFT: return PointerButton::left;
  case SDL_BUTTON_MIDDLE: return PointerButton::middle;
  case SDL_BUTTON_RIGHT: return PointerButton::right;
  default: return std::nullopt;
  }
}

} // namespace

void InputMapper::handle_event(const SDL_Event &event) {
  switch (event.type) {
  case SDL_EVENT_QUIT:
  case SDL_EVENT_WINDOW_CLOSE_REQUESTED: frame_.quit = true; break;
  case SDL_EVENT_WINDOW_MOUSE_ENTER: frame_.events.emplace_back(WindowInput::mouse_enter); break;
  case SDL_EVENT_WINDOW_MOUSE_LEAVE: frame_.events.emplace_back(WindowInput::mouse_leave); break;
  case SDL_EVENT_WINDOW_FOCUS_GAINED: frame_.events.emplace_back(WindowInput::focus_gained); break;
  case SDL_EVENT_WINDOW_FOCUS_LOST: frame_.events.emplace_back(WindowInput::focus_lost); break;
  case SDL_EVENT_WINDOW_PIXEL_SIZE_CHANGED:
  case SDL_EVENT_WINDOW_RESIZED: frame_.events.emplace_back(WindowInput::resized); break;
  case SDL_EVENT_KEY_DOWN:
  case SDL_EVENT_KEY_UP:
    if (const auto key = input_key(event.key.key)) {
      frame_.events.emplace_back(
          KeyInput{*key, event.type == SDL_EVENT_KEY_DOWN, event.key.repeat}
      );
    }
    break;
  case SDL_EVENT_MOUSE_MOTION:
    frame_.events.emplace_back(
        PointerMotion{{event.motion.x, event.motion.y}, {event.motion.xrel, event.motion.yrel}}
    );
    break;
  case SDL_EVENT_MOUSE_BUTTON_DOWN:
  case SDL_EVENT_MOUSE_BUTTON_UP:
    if (const auto button = pointer_button(event.button.button)) {
      frame_.events.emplace_back(
          PointerEdge{
              *button, {event.button.x, event.button.y}, event.type == SDL_EVENT_MOUSE_BUTTON_DOWN
          }
      );
    }
    break;
  case SDL_EVENT_MOUSE_WHEEL:
    frame_.events.emplace_back(
        PointerWheel{{event.wheel.mouse_x, event.wheel.mouse_y}, event.wheel.y}
    );
    break;
  case SDL_EVENT_TEXT_INPUT:
    if (event.text.text) frame_.events.emplace_back(TextInput{event.text.text});
    break;
  default: break;
  }
}

FrameInput InputMapper::take_frame() {
  if (SDL_GetMouseFocus()) {
    float x, y;
    SDL_GetMouseState(&x, &y);
    frame_.pointer = Vec2d{x, y};
  }
  return std::exchange(frame_, FrameInput{});
}

} // namespace flop::platform
