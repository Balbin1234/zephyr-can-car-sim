#pragma once

#include "core/vehicle.hpp"
#include "render/renderer.hpp"

#include <glm/vec2.hpp>

// How the car looks from above: body, windscreen and four wheels. The front
// wheels turn by the *actual* steering angle (VehicleState::steerAngle), so
// you can watch the rate-limited steering actuator follow the request.
//
// The state's reference point is the rear-axle centre; the body sits centred
// between the axles, with equal overhang front and rear.

// The state to draw at a moment between two physics steps: alpha = 0 gives
// `previous`, 1 gives `current`. Rendering this instead of `current` hides
// the uneven 1-2 physics steps per frame. Heading is never wrapped, so a
// plain linear blend is correct for it too.
VehicleState interpolate(const VehicleState& previous, const VehicleState& current, double alpha);

// [m] world position of the middle of the body (what the camera follows).
glm::dvec2 carBodyCenter(const VehicleState& state, const VehicleParams& params);

void drawCar(Renderer& renderer, const VehicleState& state, const VehicleParams& params);
