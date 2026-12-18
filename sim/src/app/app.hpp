#pragma once

#include "can/car_node.hpp"
#include "platform/window.hpp"
#include "render/camera2d.hpp"
#include "render/renderer.hpp"
#include "render/track_view.hpp"
#include "ui/hud.hpp"
#include "ui/response_history.hpp"

#include <cstdint>
#include <optional>

// The application: owns the window and the car, and runs the main loop.
//
// Two threads, each with its own pace:
//   - The car (CarNode) steps its physics every 10 ms on the CAN bus
//     thread, reading commands and sending sensor frames in the same loop.
//   - This main loop runs at ~60 fps: handle events -> take a snapshot ->
//     hand the car the keyboard command -> draw the snapshot -> pace.
// The renderer interpolates between the snapshot's last two steps by wall
// time, so the car moves smoothly although 100 Hz and 60 fps don't line up.
//
// Who drives is switchable with C: the keyboard, or command frames from the
// bus passed through the fail-safe (core/command_guard.hpp). The sensors go
// out in both modes.
//
// The app is also the driver's cruise-control HMI: +/- change the set speed,
// which goes out as CRUISE_SET every 100 ms for the powertrain ECU. With
// Options::hmi off it stays silent and shows the CRUISE_SET another node sends.
class App {
public:
    // --record: save frames to build/record/ for a while, then quit.
    struct Recording {
        double at       = 0.0;  // [s] after start, the first frame
        double duration = 0.0;  // [s]
        double fps      = 15.0; // frames saved per second (at most the render rate)
    };

    struct Options {
        bool startInCanMode = false; // the bus drives from the start (C still toggles)
        bool hmi            = true;  // send CRUISE_SET from the +/- keys
        double cruise       = 0.0;   // [m/s] the HMI's set speed at start
        std::optional<double> screenshotAt; // [s] after start, save one (F10 does it any time)
        std::optional<Recording> record;
        std::optional<CarNode::LaneFault> laneFault; // LANE invalid for a while, to test fail-safes
    };

    // Throws std::runtime_error if the window can't be created.
    explicit App(const Options& options);
    App(const App&)            = delete;
    App& operator=(const App&) = delete;

    void run(); // returns when the window is closed

private:
    void handleEvents();
    void handleKey(const SDL_KeyboardEvent& key);
    void setViewport(glm::ivec2 framebufferSize);
    void render(const CarNode::Snapshot& snapshot);
    void paceFrame(double frameStart);
    void saveScreenshot();
    void captureFrame(); // --record
    void recordFrame(double frameStart, const CarNode::Snapshot& snapshot);
    void changeSetpoint(double delta); // [m/s]
    std::optional<double> activeSetpoint(const CarNode::Snapshot& snapshot) const;

    // Counters for the once-per-second report on stdout.
    struct Stats {
        double windowStart         = 0.0; // [s] when this one-second window began
        int frames                 = 0;
        std::uint64_t steps        = 0; // CarNode and CanLink counters at windowStart
        std::uint64_t skippedSteps = 0;
        std::uint64_t lateTicks    = 0;
        std::uint64_t canSent      = 0;
        std::uint64_t canReceived  = 0;
    };

    Window window_; // first: everything after it may need the GL context
    Renderer renderer_; // GL objects: created after, and destroyed before, the context
    Hud hud_; // also needs the context
    Camera2D camera_{};
    CarNode car_; // physics + CAN, on the bus thread from here on
    TrackView trackView_; // built from car_'s track, so declared after it
    bool canMode_ = false; // mirrors the car's, for the C key
    const bool hmi_;
    double setpoint_ = 0.0; // [m/s] the HMI's set speed
    ResponseHistory history_{20.0}; // [s] for the HUD's plot
    double canTxRate_         = 0.0; // [frames/s] over the last second, for the HUD
    double canRxRate_         = 0.0;
    bool running_             = true;
    bool capFrameRate_        = false; // true when vsync is unavailable
    bool screenshotRequested_ = false; // F10: save the next frame
    std::optional<double> screenshotAt_; // [s] after start, from --screenshot
    std::optional<Recording> record_; // from --record; cleared when done
    int recordSlot_   = 0; // index of the next 1/fps slot to save
    int recordFrames_ = 0; // frames saved so far
    Stats stats_{};
};
