#pragma once

#include "core/vehicle.hpp"

// The keyboard as the "driver": turns the keys held right now into a
// VehicleCommand. In M3/M4 a CAN receiver produces the same struct, and the
// simulation can't tell who is driving.
//
//   Up / W      throttle (full)        Left / A    steer left
//   Down / S    brake (full)           Right / D   steer right
//
// A held steering key asks for full lock, reduced at speed so the car stays
// below a lateral acceleration a human would accept. That limit is the
// driver's judgement, so it lives here and not in the physics.
//
// Reads SDL's key state, which SDL_PollEvent keeps up to date: call it after
// handling events.
VehicleCommand readKeyboardCommand(const VehicleState& state, const VehicleParams& params);
