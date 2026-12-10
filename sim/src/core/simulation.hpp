#pragma once

#include "core/track.hpp"
#include "core/vehicle.hpp"

#include <cstdint>

// Owns the vehicle state and the track, and advances the car one fixed time
// step at a time.
//
// Simulation never reads a clock: the caller passes dt. That keeps it
// deterministic (same commands -> same states), testable faster than real
// time, and independent of the frame rate.
//
// Both the previous and the current state are kept so the renderer can
// interpolate between them.
//
// Part of sim_core: no SDL or OpenGL includes here (the build enforces it).
class Simulation {
public:
    // The car starts in the right-hand lane, facing along the track, with its
    // front bumper just behind the start line.
    Simulation(const VehicleParams& params, Track track);

    // Advance by dt seconds, applying `command` for the whole step.
    void step(const VehicleCommand& command, double dt);

    const VehicleState& previous() const;
    const VehicleState& current() const;
    const VehicleCommand& lastCommand() const;
    const VehicleParams& params() const;
    const Track& track() const;
    // Where the current state's reference point (the rear-axle centre) is on
    // the track. This is what the HUD shows and a lane-keeping ECU will read.
    const TrackPosition& trackPosition() const;
    double time() const;             // [s] simulated time since start
    std::uint64_t tickCount() const; // number of steps taken

private:
    VehicleParams params_;
    Track track_;
    VehicleState previous_{};
    VehicleState current_{};
    VehicleCommand lastCommand_{};
    TrackPosition trackPosition_{};
    double time_             = 0.0;
    std::uint64_t tickCount_ = 0;
};
