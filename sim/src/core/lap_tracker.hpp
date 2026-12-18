#pragma once

#include "core/track.hpp"

#include <cstdint>
#include <optional>

// Counts laps and scores how well the car kept its lane on each one, for the
// HUD and car_sim --headless. (scripts/lap-check.sh scores the same thing
// independently, from the bus.)
//
// The lane error is the lateral offset minus the lane centre: the car starts
// in the right-hand lane, whose centre is a quarter of the road width right
// of the centre line (-1.75 m on the 7 m road). + = left of the lane centre.
//
// A lap starts when the car crosses the start line forwards (the distance
// along the track wraps from near length() to near 0). The car starts just
// behind the line, so the first crossing starts lap 1; the few metres before
// it are not scored.
//
// Part of sim_core: pure logic, no clock. Call update() after every step.
class LapTracker {
public:
    struct Lap {
        std::uint32_t number = 0;  // 1 = the first full lap
        double time          = 0.0; // [s] simulated
        double maxLaneError  = 0.0; // [m] largest |lane error| on the lap
        double rmsLaneError  = 0.0; // [m] root mean square over the lap's steps
    };

    struct Stats {
        std::uint32_t lap   = 0;     // the lap being driven; 0 before the first crossing
        double lapTime      = 0.0;   // [s] since the last crossing (0 while lap == 0)
        double laneError    = 0.0;   // [m] now
        double maxLaneError = 0.0; // [m] so far on this lap
        std::optional<Lap> last;   // the last completed lap, if any
    };

    LapTracker(double trackLength, double laneCentre);

    void update(double simTime, const TrackPosition& position);
    const Stats& stats() const { return stats_; }

    double laneCentre() const { return laneCentre_; }

private:
    double trackLength_;
    double laneCentre_;
    std::optional<double> lastDistance_;
    double lapStartTime_   = 0.0;
    double sumSquares_     = 0.0;
    std::uint64_t samples_ = 0;
    Stats stats_{};
};

// [m] centre of the right-hand lane on a two-lane road of this width.
constexpr double rightLaneCentre(double roadWidth)
{
    return -0.25 * roadWidth;
}

// [m] how far the car can be from its lane centre before a wheel touches a
// lane line: (lane width - car width) / 2, 0.85 m with the defaults.
constexpr double laneMargin(double roadWidth, double carWidth)
{
    return 0.5 * (0.5 * roadWidth - carWidth);
}
