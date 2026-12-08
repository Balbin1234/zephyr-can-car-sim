#include "render/car_view.hpp"

#include <glm/vec4.hpp>

#include <cmath>

namespace {

constexpr glm::vec4 kBodyColor{0.93f, 0.55f, 0.16f, 1.0f};       // orange
constexpr glm::vec4 kWindscreenColor{0.20f, 0.26f, 0.33f, 1.0f}; // tinted glass
constexpr glm::vec4 kWheelColor{0.06f, 0.06f, 0.07f, 1.0f};      // rubber

constexpr glm::dvec2 kWheelSize{0.66, 0.24}; // [m] tyre length x width
constexpr double kWheelInset = 0.18;          // [m] wheel centre inside the body edge

// Car-fixed axes: x forward along the heading, y to the left (ISO 8855).
struct CarFrame {
    glm::dvec2 origin;  // rear-axle centre
    glm::dvec2 forward; // unit vector along the heading
    glm::dvec2 left;    // unit vector 90 degrees counter-clockwise from forward

    // World position of a point `along` metres forward and `across` metres left of the origin.
    glm::vec2 at(double along, double across) const
    {
        return glm::vec2{origin + along * forward + across * left};
    }
};

CarFrame frameOf(const VehicleState& state)
{
    const glm::dvec2 forward{std::cos(state.heading), std::sin(state.heading)};
    return {.origin = {state.x, state.y}, .forward = forward, .left = {-forward.y, forward.x}};
}

} // namespace

VehicleState interpolate(const VehicleState& previous, const VehicleState& current, double alpha)
{
    return {
        .x          = std::lerp(previous.x, current.x, alpha),
        .y          = std::lerp(previous.y, current.y, alpha),
        .heading    = std::lerp(previous.heading, current.heading, alpha),
        .speed      = std::lerp(previous.speed, current.speed, alpha),
        .steerAngle = std::lerp(previous.steerAngle, current.steerAngle, alpha),
    };
}

glm::dvec2 carBodyCenter(const VehicleState& state, const VehicleParams& params)
{
    const CarFrame car = frameOf(state);
    return car.origin + 0.5 * params.wheelbase * car.forward;
}

void drawCar(Renderer& renderer, const VehicleState& state, const VehicleParams& params)
{
    const CarFrame car     = frameOf(state);
    const auto heading     = static_cast<float>(state.heading);
    const auto wheelAngle  = static_cast<float>(state.heading + state.steerAngle);
    const double halfTrack = 0.5 * params.width - kWheelInset;
    const glm::vec2 bodySize{params.length, params.width};
    const glm::vec2 wheelSize{kWheelSize};

    // Body centred between the axles.
    const double bodyMiddle = 0.5 * params.wheelbase;
    renderer.drawRect(car.at(bodyMiddle, 0.0), bodySize, heading, kBodyColor);

    // Windscreen just ahead of the middle: shows which end is the front even
    // when the wheels point straight.
    const glm::vec2 windscreenSize{0.11 * params.length, 0.8 * params.width};
    renderer.drawRect(car.at(bodyMiddle + 0.12 * params.length, 0.0), windscreenSize, heading,
                      kWindscreenColor);

    // Rear wheels on the rear axle, front wheels on the front axle turned by the
    // actual steering angle. (Both front wheels use the same angle: the
    // single-track "bicycle" model has one front wheel on the centre line.)
    for (const double side : {+1.0, -1.0}) {
        renderer.drawRect(car.at(0.0, side * halfTrack), wheelSize, heading, kWheelColor);
        renderer.drawRect(car.at(params.wheelbase, side * halfTrack), wheelSize, wheelAngle,
                          kWheelColor);
    }
}
