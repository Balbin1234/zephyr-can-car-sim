#include "core/lap_tracker.hpp"

#include <algorithm>
#include <cmath>

LapTracker::LapTracker(double trackLength, double laneCentre)
    : trackLength_(trackLength), laneCentre_(laneCentre)
{
}

void LapTracker::update(double simTime, const TrackPosition& position)
{
    const double error = position.lateralOffset - laneCentre_;
    stats_.laneError   = error;

    // Forwards over the line: the distance falls by more than half a lap in
    // one step. (Backwards it would jump up; the car can't reverse.)
    const bool crossed = lastDistance_ && *lastDistance_ - position.distance > 0.5 * trackLength_;
    lastDistance_      = position.distance;

    if (crossed) {
        if (stats_.lap > 0) {
            stats_.last = Lap{
                .number       = stats_.lap,
                .time         = simTime - lapStartTime_,
                .maxLaneError = stats_.maxLaneError,
                .rmsLaneError = std::sqrt(
                    sumSquares_ / static_cast<double>(std::max<std::uint64_t>(samples_, 1))),
            };
        }
        ++stats_.lap;
        lapStartTime_       = simTime;
        stats_.maxLaneError = 0.0;
        sumSquares_         = 0.0;
        samples_            = 0;
    }

    if (stats_.lap == 0) {
        return; // not on a scored lap yet
    }
    stats_.lapTime      = simTime - lapStartTime_;
    stats_.maxLaneError = std::max(stats_.maxLaneError, std::abs(error));
    sumSquares_ += error * error;
    ++samples_;
}
