// glad must come before anything that could pull in OpenGL headers.
#include <glad/gl.h>

#include "app/app.hpp"

#include "platform/keyboard.hpp"
#include "render/car_view.hpp"

#include <algorithm>
#include <chrono>
#include <format>
#include <iostream>
#include <thread>

namespace {

constexpr int kWindowWidth  = 1280;
constexpr int kWindowHeight = 720;

constexpr double kTargetFrameTime = 1.0 / 60.0; // [s] frame cap when vsync is unavailable

constexpr double kPixelsPerMeter = 20.0; // camera zoom: 64 m x 36 m visible at 1280x720

constexpr const char* kCanInterface = "vcan0";

// Wall-clock time in seconds, on the same clock as the car's 10 ms loop
// (steady_clock = CLOCK_MONOTONIC), so the rates on stdout and in the HUD
// agree with the bus. SDL_GetTicksNS() would use CLOCK_MONOTONIC_RAW, which
// isn't adjusted by time sync: under WSL it can run several percent faster.
double nowSeconds()
{
    return std::chrono::duration<double>(CarNode::Clock::now().time_since_epoch()).count();
}

double secondsSince(CarNode::Clock::time_point then)
{
    return std::chrono::duration<double>(CarNode::Clock::now() - then).count();
}

} // namespace

App::App(bool startInCanMode)
    : window_("Car Sim", kWindowWidth, kWindowHeight), hud_(window_.handle(), window_.glContext()),
      car_(VehicleParams{}, makeDefaultTrack(), kCanInterface, startInCanMode),
      trackView_(car_.track()), canMode_(startInCanMode)
{
    if (!window_.setVsync(true)) {
        capFrameRate_ = true;
        std::cout << "vsync not available: capping at 60 fps\n";
    }

    // The framebuffer can differ from the window size (display scaling), so ask for it.
    camera_.pixelsPerMeter = kPixelsPerMeter;
    setViewport(window_.framebufferSize());

    std::cout << "drive: Up/W throttle | Down/S brake | Left/A, Right/D steer\n"
              << "keys:  C keyboard/CAN driving | Esc quit | F11 toggle frame cap | "
                 "F12 stall physics 1 s (tests the catch-up cap)\n";
}

void App::run()
{
    stats_.windowStart = nowSeconds();

    while (running_) {
        const double frameStart = nowSeconds();

        handleEvents(); // also updates SDL's key state
        const CarNode::Snapshot snapshot = car_.snapshot();
        // The keys are sampled once per frame; the car's loop uses that
        // command for every step until the next frame (sample-and-hold).
        car_.setKeyboardCommand(readKeyboardCommand(snapshot.current, car_.params()));
        render(snapshot);
        window_.swap();

        recordFrame(frameStart, snapshot);
        if (capFrameRate_) {
            paceFrame(frameStart);
        }
    }
}

void App::handleEvents()
{
    SDL_Event event;
    while (SDL_PollEvent(&event)) {
        hud_.processEvent(event);
        switch (event.type) {
        case SDL_EVENT_QUIT:
            running_ = false;
            break;
        case SDL_EVENT_KEY_DOWN:
            handleKey(event.key);
            break;
        case SDL_EVENT_WINDOW_PIXEL_SIZE_CHANGED:
            setViewport({event.window.data1, event.window.data2});
            break;
        default:
            break;
        }
    }
}

void App::handleKey(const SDL_KeyboardEvent& key)
{
    if (key.repeat) {
        return; // held keys auto-repeat; these keys act once per press
    }
    switch (key.key) {
    case SDLK_ESCAPE:
        running_ = false;
        break;
    case SDLK_C:
        canMode_ = !canMode_;
        car_.setCanMode(canMode_);
        std::cout << (canMode_ ? "CAN drives\n" : "keyboard drives\n");
        break;
    case SDLK_F11: // debug: compare capped vs uncapped timing
        capFrameRate_ = !capFrameRate_;
        std::cout << "frame cap " << (capFrameRate_ ? "on" : "off") << '\n';
        break;
    case SDLK_F12: // debug: the physics loop sleeps 1 s; it catches up 0.25 s of it
        car_.stall(std::chrono::seconds(1));
        break;
    default:
        break;
    }
}

void App::setViewport(glm::ivec2 framebufferSize)
{
    renderer_.resize(framebufferSize); // GL viewport + anti-aliasing buffer
    camera_.viewportSize = framebufferSize;
}

void App::render(const CarNode::Snapshot& snapshot)
{
    // Draw the car where it is *now*: between the last two steps, by how much
    // of a step has passed since the last one ran. This lags the physics by
    // one step (10 ms) in exchange for smooth motion.
    const double alpha     = std::clamp(secondsSince(snapshot.steppedAt) / CarNode::kDt, 0.0, 1.0);
    const VehicleState car = interpolate(snapshot.previous, snapshot.current, alpha);

    camera_.center = carBodyCenter(car, car_.params()); // follow the car, north-up
    renderer_.beginFrame(camera_);
    renderer_.drawGrid();
    trackView_.draw(renderer_);
    drawCar(renderer_, car, car_.params());
    renderer_.endFrame();

    // The HUD goes on top, straight into the window.
    const CanLink::Status bus = car_.busStatus();
    hud_.draw({
        .car           = car,
        .command       = snapshot.command,
        .onTrack       = snapshot.onTrack,
        .headingError  = headingError(car.heading, snapshot.onTrack.heading),
        .trackLength   = car_.track().length(),
        .trackWidth    = car_.track().width(),
        .maxSteerAngle = car_.params().maxSteerAngle,
        .bus =
            {
                .canMode     = snapshot.canMode,
                .interface   = car_.interface(),
                .connected   = bus.connected,
                .error       = bus.error,
                .txPerSecond = canTxRate_,
                .rxPerSecond = canRxRate_,
                .commands    = snapshot.busCommands,
                .steerOk     = snapshot.guarded.steerOk,
                .driveOk     = snapshot.guarded.driveOk,
            },
    });
}

void App::paceFrame(double frameStart)
{
    const double remaining = frameStart + kTargetFrameTime - nowSeconds();
    if (remaining > 0.0) {
        // Measured on CLOCK_MONOTONIC like everything else (SDL_DelayPrecise
        // would count on CLOCK_MONOTONIC_RAW). Linux wakes within ~0.1 ms.
        std::this_thread::sleep_for(std::chrono::duration<double>(remaining));
    }
}

void App::recordFrame(double frameStart, const CarNode::Snapshot& snapshot)
{
    ++stats_.frames;

    const double elapsed = frameStart - stats_.windowStart;
    if (elapsed < 1.0) {
        return;
    }

    const CanLink::Status bus = car_.busStatus();
    canTxRate_                = static_cast<double>(bus.sent - stats_.canSent) / elapsed;
    canRxRate_                = static_cast<double>(bus.received - stats_.canReceived) / elapsed;

    std::cout << std::format("{:7.1f} fps | {:5.1f} ticks/s | {} late, {} skipped | "
                             "sim {:8.2f} s, wall {:8.2f} s | CAN tx {:.0f}/s rx {:.0f}/s{}\n",
                             stats_.frames / elapsed,
                             static_cast<double>(snapshot.steps - stats_.steps) / elapsed,
                             bus.lateTicks - stats_.lateTicks,
                             snapshot.skippedSteps - stats_.skippedSteps, snapshot.simTime,
                             secondsSince(car_.startedAt()), canTxRate_, canRxRate_,
                             bus.connected ? "" : " (" + bus.error + ")")
              << std::flush;
    stats_ = Stats{.windowStart  = frameStart,
                   .steps        = snapshot.steps,
                   .skippedSteps = snapshot.skippedSteps,
                   .lateTicks    = bus.lateTicks,
                   .canSent      = bus.sent,
                   .canReceived  = bus.received};
}
