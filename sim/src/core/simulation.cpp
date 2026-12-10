#include "core/simulation.hpp"

#include <cmath>
#include <utility>

namespace {

constexpr double kStartLineGap = 1.0; // [m] from the front bumper to the start line

VehicleState startState(const Track& track, const VehicleParams& params)
{
    // The rear axle sits wheelbase + front overhang + gap behind the line.
    const double frontOverhang = 0.5 * (params.length - params.wheelbase);
    const double distance      = -(params.wheelbase + frontOverhang + kStartLineGap);

    // Centre of the right-hand lane: a quarter of the road width right of the centre line.
    const double heading = track.headingAt(distance);
    const glm::dvec2 left{-std::sin(heading), std::cos(heading)};
    const glm::dvec2 position = track.pointAt(distance) - 0.25 * track.width() * left;
    return {.x = position.x, .y = position.y, .heading = heading};
}

} // namespace

Simulation::Simulation(const VehicleParams& params, Track track)
    : params_(params), track_(std::move(track)), previous_(startState(track_, params_)),
      current_(previous_), trackPosition_(track_.locate({current_.x, current_.y}))
{
}

void Simulation::step(const VehicleCommand& command, double dt)
{
    previous_      = current_;
    current_       = stepVehicle(current_, command, params_, dt);
    trackPosition_ = track_.locate({current_.x, current_.y});
    lastCommand_   = command;
    time_ += dt;
    ++tickCount_;
}

const VehicleState& Simulation::previous() const
{
    return previous_;
}

const VehicleState& Simulation::current() const
{
    return current_;
}

const VehicleCommand& Simulation::lastCommand() const
{
    return lastCommand_;
}

const VehicleParams& Simulation::params() const
{
    return params_;
}

const Track& Simulation::track() const
{
    return track_;
}

const TrackPosition& Simulation::trackPosition() const
{
    return trackPosition_;
}

double Simulation::time() const
{
    return time_;
}

std::uint64_t Simulation::tickCount() const
{
    return tickCount_;
}
