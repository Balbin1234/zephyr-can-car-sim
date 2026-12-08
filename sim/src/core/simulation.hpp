#pragma once

#include "core/vehicle.hpp"

#include <cstdint>

// Owns the vehicle state and advances it one fixed time step at a time.
//
// Simulation never reads a clock: the caller passes dt. That keeps it
// deterministic (same commands -> same states), testable faster than real
// time, and independent of the frame rate.
//
// Both the previous and the current state are kept so the renderer can
// interpolate between them (step 3).
//
// Part of sim_core: no SDL or OpenGL includes here (the build enforces it).
class Simulation {
public:
    explicit Simulation(const VehicleParams& params);

    // Advance by dt seconds, applying `command` for the whole step.
    void step(const VehicleCommand& command, double dt);

    const VehicleState& previous() const;
    const VehicleState& current() const;
    const VehicleCommand& lastCommand() const;
    const VehicleParams& params() const;
    double time() const;             // [s] simulated time since start
    std::uint64_t tickCount() const; // number of steps taken

private:
    VehicleParams params_;
    VehicleState previous_{};
    VehicleState current_{};
    VehicleCommand lastCommand_{};
    double time_             = 0.0;
    std::uint64_t tickCount_ = 0;
};
