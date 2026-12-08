#include "platform/keyboard.hpp"

#include <SDL3/SDL.h>

#include <algorithm>
#include <cmath>

namespace {

// [m/s^2] the driver keeps the car's lateral acceleration below this. In the
// kinematic model a_lat = v^2 * tan(steer) / wheelbase, so at speed v the
// steering is limited to atan(kMaxLateralAccel * wheelbase / v^2). Full lock
// is available below ~21 km/h; at 100 km/h it's about 2.5 degrees.
constexpr double kMaxLateralAccel = 8.0;

double steerLimit(double speed, const VehicleParams& params)
{
    const double v2 = speed * speed;
    if (v2 < 1e-6) {
        return params.maxSteerAngle;
    }
    return std::min(params.maxSteerAngle, std::atan(kMaxLateralAccel * params.wheelbase / v2));
}

// Scancodes name physical key positions, so WASD stays in the same place on
// any keyboard layout.
bool held(const bool* keys, SDL_Scancode a, SDL_Scancode b)
{
    return keys[a] || keys[b];
}

} // namespace

VehicleCommand readKeyboardCommand(const VehicleState& state, const VehicleParams& params)
{
    // One bool per scancode: true while the key is down. Reading the state
    // (not key-down events) gives continuous input with no key-repeat effects.
    const bool* keys = SDL_GetKeyboardState(nullptr);

    const double limit = steerLimit(state.speed, params);
    double steer       = 0.0; // both steering keys held cancel out
    if (held(keys, SDL_SCANCODE_LEFT, SDL_SCANCODE_A)) {
        steer += limit;
    }
    if (held(keys, SDL_SCANCODE_RIGHT, SDL_SCANCODE_D)) {
        steer -= limit;
    }

    return {
        .throttle   = held(keys, SDL_SCANCODE_UP, SDL_SCANCODE_W) ? 1.0 : 0.0,
        .brake      = held(keys, SDL_SCANCODE_DOWN, SDL_SCANCODE_S) ? 1.0 : 0.0,
        .steerAngle = steer,
    };
}
