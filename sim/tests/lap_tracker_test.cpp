// Checks for the lap counter and lane-error score (core/lap_tracker.cpp),
// driven with made-up track positions: no physics, no track geometry.
//
// Run:  scripts/test.sh      (or: ctest --test-dir build/sim --output-on-failure)

#include "check.hpp"
#include "core/lap_tracker.hpp"

#include <cmath>
#include <format>

namespace {

using test::check;
using test::near;

constexpr double kLength = 100.0; // [m] a short made-up lap
constexpr double kCentre = -1.75; // [m] right lane centre on a 7 m road
constexpr double kDt     = 0.01;  // [s]

// Drives `metres` at `speed` from `distance`, at `offset` from the centre
// line; returns where it ended. time advances by kDt per step.
double drive(LapTracker& laps, double& time, double distance, double metres, double speed,
             double offset)
{
    const int steps = static_cast<int>(std::lround(metres / (speed * kDt)));
    for (int i = 0; i < steps; ++i) {
        time += kDt;
        distance = std::fmod(distance + speed * kDt, kLength);
        laps.update(time, {.distance = distance, .lateralOffset = offset, .heading = 0.0});
    }
    return distance;
}

void helpers()
{
    check(near(rightLaneCentre(7.0), -1.75, 1e-12) && near(laneMargin(7.0, 1.8), 0.85, 1e-12),
          "right lane centre and lane margin on the default road",
          std::format("{:.2f} m, {:.2f} m", rightLaneCentre(7.0), laneMargin(7.0, 1.8)));
}

void nothingScoredBeforeTheLine()
{
    LapTracker laps(kLength, kCentre);
    double t = 0.0;
    drive(laps, t, kLength - 5.0, 4.0, 10.0, kCentre + 2.0); // way off, but before the line
    const auto& s = laps.stats();
    check(s.lap == 0 && s.maxLaneError == 0.0 && !s.last && near(s.laneError, 2.0, 1e-12),
          "before the first crossing: lap 0, nothing scored, the lane error still shown",
          std::format("lap {}, worst {:.2f} m, now {:+.2f} m", s.lap, s.maxLaneError, s.laneError));
}

void lapsAreTimedAndScored()
{
    LapTracker laps(kLength, kCentre);
    double t = 0.0;
    double d = drive(laps, t, kLength - 1.0, 2.0, 10.0, kCentre); // crosses: lap 1 starts
    check(laps.stats().lap == 1, "crossing the line starts lap 1",
          std::format("lap {}", laps.stats().lap));

    // Lap 1: half at the centre, half 0.4 m left of it -> worst 0.4, rms 0.4/sqrt(2).
    d             = drive(laps, t, d, 50.0, 10.0, kCentre);
    d             = drive(laps, t, d, 50.0, 10.0, kCentre + 0.4);
    const auto& s = laps.stats();
    check(s.lap == 2 && s.last && s.last->number == 1, "a full lap later: lap 2, lap 1 done",
          std::format("lap {}, last {}", s.lap, s.last ? s.last->number : 0));
    if (s.last) {
        check(near(s.last->time, 10.0, 0.02), "lap time = length / speed",
              std::format("{:.3f} s, expected 10", s.last->time));
        check(near(s.last->maxLaneError, 0.4, 1e-9) &&
                  near(s.last->rmsLaneError, 0.4 / std::sqrt(2.0), 0.01),
              "worst and rms lane error of the lap",
              std::format("worst {:.3f} m, rms {:.3f} m (expected 0.400, {:.3f})",
                          s.last->maxLaneError, s.last->rmsLaneError, 0.4 / std::sqrt(2.0)));
    }
    check(s.maxLaneError < 0.5, "the new lap starts with a clean score",
          std::format("worst so far {:.2f} m", s.maxLaneError));

    // A right-hand excursion counts by its size.
    drive(laps, t, d, 30.0, 10.0, kCentre - 0.9);
    check(near(laps.stats().maxLaneError, 0.9, 1e-9) && near(laps.stats().laneError, -0.9, 1e-9),
          "right of the lane centre is negative, scored by its size",
          std::format("now {:+.2f} m, worst {:.2f} m", laps.stats().laneError,
                      laps.stats().maxLaneError));
}

} // namespace

int main()
{
    helpers();
    nothingScoredBeforeTheLine();
    lapsAreTimedAndScored();
    return test::report();
}
