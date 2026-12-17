#pragma once

#include <cmath>
#include <deque>

// The last few seconds of the speed loop, for the HUD's response plot:
// what the driver asked for, what the car did, and what the pedals were.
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
