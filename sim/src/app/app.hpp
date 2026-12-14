#pragma once

#include "can/vehicle_bus.hpp"
#include "core/command_guard.hpp"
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
// The car is also a node on the CAN bus (VehicleBus): after each frame's
// physics steps it publishes its sensor readings, which the link's thread
// sends at fixed rates. Who drives is switchable with C: the keyboard, or
// command frames from the bus passed through the fail-safe
// (core/command_guard.hpp). The sensors go out in both modes.
class App {
public:
    // startInCanMode: the bus drives from the start (C still toggles).
    // Throws std::runtime_error if the window can't be created.
    explicit App(bool startInCanMode = false);
    App(const App&)            = delete;
    App& operator=(const App&) = delete;

    void run(); // returns when the window is closed

private:
    void handleEvents();
    void handleKey(const SDL_KeyboardEvent& key);
    void readCommand(); // from the keyboard or the bus, depending on canMode_
    int stepSimulation(double frameTime); // returns the number of steps taken
    void publishSensors();                // the latest physics state onto the bus
    void setViewport(glm::ivec2 framebufferSize);
    void render();
    void paceFrame(double frameStart);
    void recordFrame(double frameStart, int steps, bool clamped);

    // Counters for the once-per-second report on stdout.
    struct Stats {
        double windowStart        = 0.0; // [s] when this one-second window began
        int frames                = 0;
        std::uint64_t steps       = 0;
        int maxStepsPerFrame      = 0;
        int clampedFrames         = 0; // frames whose time was cut to kMaxFrameTime
        std::uint64_t canSent     = 0; // CanLink counters at windowStart, for the rates
        std::uint64_t canReceived = 0;
    };

    Window window_;     // first: everything after it may need the GL context
    Renderer renderer_; // GL objects: created after, and destroyed before, the context
    Hud hud_;           // also needs the context
    Camera2D camera_{};
    Simulation sim_;
    TrackView trackView_; // built from sim_'s track, so declared after it
    VehicleBus bus_;
    bool canMode_ = false;       // false: the keyboard drives
    BusCommands busCommands_{};  // latest decoded command frames
    GuardedCommand guarded_{};   // the fail-safe's verdict on them
    double canTxRate_ = 0.0;     // [frames/s] over the last second, for the HUD
    double canRxRate_ = 0.0;
    VehicleCommand command_{}; // sampled once per frame
    double accumulator_ = 0.0; // [s] wall time not yet simulated, always < kDt after a frame
    double alpha_       = 0.0; // [0..1) accumulator_ / kDt: where to draw between two steps
    double startTime_   = 0.0; // [s] wall time when run() started
    bool running_       = true;
    bool capFrameRate_  = false; // true when vsync is unavailable
    Stats stats_{};
};
