#pragma once

#include "can/vehicle_bus.hpp"
#include "core/command_guard.hpp"
#include "core/lap_tracker.hpp"
#include "core/track.hpp"
#include "core/vehicle.hpp"
#include "ui/response_history.hpp"

#include <SDL3/SDL.h>

#include <optional>
#include <string>

// The CAN side of the HUD: who drives, the link's health, and the command frames.
struct HudBus {
    bool canMode = false;   // false: keyboard drives
    std::string interface;  // e.g. "vcan0"
    bool connected = false;
    std::string error;      // why not connected
    double txPerSecond = 0; // [frames/s] over the last second
    double rxPerSecond = 0;
    BusCommands commands;   // latest command frames: state and age
    bool steerOk = false;   // the fail-safe's verdict (see core/command_guard.hpp)
    bool driveOk = false;
};

// Cruise control as the driver sees it.
struct HudCruise {
    bool hmi = true;                // true: we send CRUISE_SET (+/- keys)
    std::optional<double> setpoint; // [m/s] what the ECU is told to hold, if anything
    BusSetpoint bus;                // CRUISE_SET from another node
};

// Everything the HUD shows for one frame. A plain struct, so the HUD doesn't
// care where the numbers come from.
struct HudData {
    VehicleState car;         // as drawn (interpolated)
    VehicleCommand command;   // what the physics is applying
    TrackPosition onTrack;    // where the car is on the track
    double headingError  = 0; // [rad] car heading - road heading, + = pointing left
    double trackLength   = 0; // [m]
    double trackWidth    = 0; // [m]
    double maxSteerAngle = 0; // [rad] full lock, the steering bar's scale
    double laneMargin    = 0; // [m] lane error at which a wheel touches the lane line
    LapTracker::Stats laps;   // lap count and lane error
    HudCruise cruise;
    const ResponseHistory* history = nullptr; // for the response plot; null: no plot
    HudBus bus;
};

// The heads-up display: a small panel in the top-left corner with who drives
// (keyboard or CAN), speed, the cruise set speed, steering (actual vs
// requested), throttle/brake, the track position with lap and lane error,
// and the CAN bus status;
// and plots in the bottom-right corner of both control loops over the last
// 20 s: lane error and steering (actual, requested, what the curve needs),
// then set speed and speed, throttle and brake. For tuning the ECUs.
//
// Drawn with Dear ImGui, an "immediate mode" UI library: every frame the code
// simply describes what to show, and ImGui turns that into triangles. There
// are no widget objects to create, update or destroy.
//
// Owns ImGui's context and its two backends (SDL3 for window events, OpenGL 3
// for drawing). Like Window, each is a member that cleans up after itself, so
// a failure halfway through the constructor releases what was already set up.
//
// Needs the Window's GL context: construct it after the Window.
class Hud {
public:
    Hud(SDL_Window* window, SDL_GLContext context); // throws std::runtime_error
    Hud(const Hud&)            = delete;
    Hud& operator=(const Hud&) = delete;

    // Pass every SDL event, so ImGui knows the window size, focus and so on.
    void processEvent(const SDL_Event& event);

    // Draws the panel over whatever is in the window. Call after the scene,
    // before swapping.
    void draw(const HudData& data);

private:
    struct Context {
        Context();
        ~Context();
        Context(const Context&)            = delete;
        Context& operator=(const Context&) = delete;
    };
    struct PlatformBackend {
        PlatformBackend(SDL_Window* window, SDL_GLContext context);
        ~PlatformBackend();
        PlatformBackend(const PlatformBackend&)            = delete;
        PlatformBackend& operator=(const PlatformBackend&) = delete;
    };
    struct RendererBackend {
        RendererBackend();
        ~RendererBackend();
        RendererBackend(const RendererBackend&)            = delete;
        RendererBackend& operator=(const RendererBackend&) = delete;
    };

    // Set up in this order, shut down in reverse.
    Context context_;
    PlatformBackend platform_;
    RendererBackend renderer_;
};
