#pragma once

#include "core/simulation.hpp"
#include "platform/window.hpp"
#include "render/camera2d.hpp"
#include "render/renderer.hpp"
#include "render/track_view.hpp"
#include "ui/hud.hpp"

#include <cstdint>

// The application: owns the window and the simulation and runs the main loop.
//
// Each frame:  measure wall time -> handle events -> run as many fixed physics
// steps as that time allows -> render -> pace the frame.
// Physics always advances in steps of exactly kDt (10 ms), whatever the frame
// rate; leftover time carries over in the accumulator.
//
// In M3 a CAN interface joins the members and produces command_ instead of
// the keyboard.
class App {
public:
    App(); // throws std::runtime_error if the window can't be created
    App(const App&)            = delete;
    App& operator=(const App&) = delete;

    void run(); // returns when the window is closed

private:
    void handleEvents();
    void handleKey(const SDL_KeyboardEvent& key);
    int stepSimulation(double frameTime); // returns the number of steps taken
    void setViewport(glm::ivec2 framebufferSize);
    void render();
    void paceFrame(double frameStart);
    void recordFrame(double frameStart, int steps, bool clamped);

    // Counters for the once-per-second report on stdout.
    struct Stats {
        double windowStart   = 0.0; // [s] when this one-second window began
        int frames           = 0;
        std::uint64_t steps  = 0;
        int maxStepsPerFrame = 0;
        int clampedFrames    = 0; // frames whose time was cut to kMaxFrameTime
    };

    Window window_;     // first: everything after it may need the GL context
    Renderer renderer_; // GL objects: created after, and destroyed before, the context
    Hud hud_;           // also needs the context
    Camera2D camera_{};
    Simulation sim_;
    TrackView trackView_; // built from sim_'s track, so declared after it
    VehicleCommand command_{}; // from the keyboard, sampled once per frame
    double accumulator_ = 0.0; // [s] wall time not yet simulated, always < kDt after a frame
    double alpha_       = 0.0; // [0..1) accumulator_ / kDt: where to draw between two steps
    double startTime_   = 0.0; // [s] wall time when run() started
    bool running_       = true;
    bool capFrameRate_  = false; // true when vsync is unavailable
    Stats stats_{};
};
