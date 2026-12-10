#include "core/vehicle.hpp"

#include <algorithm>
#include <cmath>

// Kinematic bicycle model, one semi-implicit Euler step: steering and speed
// are updated first, and the pose then uses the new values.
VehicleState stepVehicle(const VehicleState& state, const VehicleCommand& command,
                         const VehicleParams& params, double dt)
{
    VehicleState next = state;

    // Steering actuator: move toward the request at most maxSteerRate,
    // never past full lock.
    const double targetSteer =
        std::clamp(command.steerAngle, -params.maxSteerAngle, params.maxSteerAngle);
    const double errorSteer   = targetSteer - state.steerAngle;
    const double maxSteerStep = params.maxSteerRate * dt;
    next.steerAngle = state.steerAngle + std::clamp(errorSteer, -maxSteerStep, maxSteerStep);

    // Speed: drive and brake minus rolling resistance and drag [m/s^2]; no reverse.
    const double accel = command.throttle * params.maxAccel - command.brake * params.maxBrakeDecel -
                         params.rollingDecel - params.dragCoeff * state.speed * state.speed;
    next.speed = std::max(0.0, state.speed + accel * dt);

    // Pose of the rear-axle centre. Heading is not wrapped.
    next.heading = state.heading + next.speed * std::tan(next.steerAngle) / params.wheelbase * dt;
    next.x       = state.x + next.speed * std::cos(next.heading) * dt;
    next.y       = state.y + next.speed * std::sin(next.heading) * dt;
    return next;
}
