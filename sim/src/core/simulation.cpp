#include "core/simulation.hpp"

Simulation::Simulation(const VehicleParams& params) : params_(params) {}

void Simulation::step(const VehicleCommand& command, double dt)
{
    previous_ = current_;

    // Step 3: the kinematic bicycle model updates current_ here.

    lastCommand_ = command;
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

double Simulation::time() const
{
    return time_;
}

std::uint64_t Simulation::tickCount() const
{
    return tickCount_;
}
