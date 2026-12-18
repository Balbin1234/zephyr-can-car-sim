#pragma once

#include <cmath>
#include <deque>

// The last few seconds of both control loops, for the HUD's plots. Speed:
// what the driver asked for, what the car did, and what the pedals were.
// Lane: how far the car is from its lane centre, how it points, and the
// steering asked for, applied, and needed by the road's curve.
//
// The app adds one sample per physics step it sees (about 60 per second, one
// per rendered frame) and old samples fall off the front. Plain data, no
// drawing: the HUD reads it.
class ResponseHistory {
public:
    struct Sample {
        double time     = 0.0; // [s] simulated time
        double setpoint = NAN; // [m/s] NAN while there is no (fresh) setpoint
        double speed    = 0.0; // [m/s]
        double throttle = 0.0; // [0..1] applied
        double brake    = 0.0; // [0..1] applied

        double laneError    = 0.0; // [m] from the right lane's centre, +left
        double headingError = 0.0; // [rad] car heading - road heading, +left
        double steerRequest = 0.0; // [rad] front-wheel angle the command asks for
        double steerActual  = 0.0; // [rad] front-wheel angle now
        double steerRoad    = 0.0; // [rad] atan(wheelbase * curvature): what the curve needs
    };

    explicit ResponseHistory(double window) : window_(window) {}

    void add(const Sample& sample)
    {
        if (!samples_.empty() && sample.time <= samples_.back().time) {
            return; // same step as last frame: nothing new
        }
        samples_.push_back(sample);
        while (samples_.front().time < sample.time - window_) {
            samples_.pop_front();
        }
    }

    const std::deque<Sample>& samples() const { return samples_; }
    double window() const { return window_; } // [s]

private:
    double window_;
    std::deque<Sample> samples_;
};
