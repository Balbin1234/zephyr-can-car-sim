// glad must come before anything that could pull in OpenGL headers.
#include <glad/gl.h>

#include "app/app.hpp"

#include "platform/keyboard.hpp"
#include "render/car_view.hpp"

#include <algorithm>
#include <format>
#include <iostream>

namespace {

constexpr int kWindowWidth  = 1280;
constexpr int kWindowHeight = 720;

constexpr double kDt              = 0.01;       // [s] physics step -> 100 Hz
constexpr double kMaxFrameTime    = 0.25;       // [s] clamp -> at most 25 steps per frame
constexpr double kTargetFrameTime = 1.0 / 60.0; // [s] frame cap when vsync is unavailable

constexpr double kPixelsPerMeter = 20.0; // camera zoom: 64 m x 36 m visible at 1280x720

// Wall-clock time in seconds since SDL_Init. Converting before dividing
// matters: SDL_GetTicksNS() is an integer, and integer division would
// truncate to whole seconds.
double nowSeconds()
{
    return static_cast<double>(SDL_GetTicksNS()) / static_cast<double>(SDL_NS_PER_SECOND);
}

} // namespace

App::App()
    : window_("Car Sim", kWindowWidth, kWindowHeight), hud_(window_.handle(), window_.glContext()),
      sim_(VehicleParams{}, makeDefaultTrack()), trackView_(sim_.track())
{
    if (!window_.setVsync(true)) {
        capFrameRate_ = true;
        std::cout << "vsync not available: capping at 60 fps\n";
    }

    // The framebuffer can differ from the window size (display scaling), so ask for it.
    camera_.pixelsPerMeter = kPixelsPerMeter;
    setViewport(window_.framebufferSize());

    std::cout << "drive: Up/W throttle | Down/S brake | Left/A, Right/D steer\n"
              << "keys:  Esc quit | F11 toggle frame cap | F12 freeze 1 s (tests the clamp)\n";
}

void App::run()
{
    startTime_          = nowSeconds();
    stats_.windowStart  = startTime_;
    double previousTime = startTime_;

    while (running_) {
        const double frameStart   = nowSeconds();
        const double rawFrameTime = frameStart - previousTime;
        previousTime              = frameStart;

        // After a stall (breakpoint, window drag, F12) don't try to catch up
        // all at once: that can snowball into the "spiral of death". Simulate
        // at most kMaxFrameTime and let simulated time fall behind instead.
        const bool clamped     = rawFrameTime > kMaxFrameTime;
        const double frameTime = std::min(rawFrameTime, kMaxFrameTime);

        handleEvents(); // also updates SDL's key state
        // Sample the driver once per frame; every physics step this frame
        // uses that command (sample-and-hold, like a real actuator input).
        command_        = readKeyboardCommand(sim_.current(), sim_.params());
        const int steps = stepSimulation(frameTime);
        render();
        window_.swap();

        recordFrame(frameStart, steps, clamped);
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
    case SDLK_F11: // debug: compare capped vs uncapped timing
        capFrameRate_ = !capFrameRate_;
        std::cout << "frame cap " << (capFrameRate_ ? "on" : "off") << '\n';
        break;
    case SDLK_F12: // debug: simulate a 1 s hiccup; the next frame gets clamped
        SDL_Delay(1000);
        break;
    default:
        break;
    }
}

int App::stepSimulation(double frameTime)
{
    accumulator_ += frameTime;

    int steps = 0;
    while (accumulator_ >= kDt) {
        sim_.step(command_, kDt);
        accumulator_ -= kDt;
        ++steps;
    }

    // How far we are between the last two steps; the renderer will draw
    // lerp(previous, current, alpha_) to hide the uneven steps per frame.
    alpha_ = accumulator_ / kDt;
    return steps;
}

void App::setViewport(glm::ivec2 framebufferSize)
{
    renderer_.resize(framebufferSize); // GL viewport + anti-aliasing buffer
    camera_.viewportSize = framebufferSize;
}

void App::render()
{
    // Draw where the car is *now*, between the last two physics steps.
    const VehicleState car = interpolate(sim_.previous(), sim_.current(), alpha_);

    camera_.center = carBodyCenter(car, sim_.params()); // follow the car, north-up
    renderer_.beginFrame(camera_);
    renderer_.drawGrid();
    trackView_.draw(renderer_);
    drawCar(renderer_, car, sim_.params());
    renderer_.endFrame();

    // The HUD goes on top, straight into the window.
    hud_.draw({
        .car           = car,
        .command       = sim_.lastCommand(),
        .onTrack       = sim_.trackPosition(),
        .trackLength   = sim_.track().length(),
        .trackWidth    = sim_.track().width(),
        .maxSteerAngle = sim_.params().maxSteerAngle,
    });
}

void App::paceFrame(double frameStart)
{
    const double remaining = frameStart + kTargetFrameTime - nowSeconds();
    if (remaining > 0.0) {
        // SDL_DelayPrecise sleeps most of the time and busy-waits the last
        // bit, so frames stay evenly spaced.
        SDL_DelayPrecise(static_cast<Uint64>(remaining * static_cast<double>(SDL_NS_PER_SECOND)));
    }
}

void App::recordFrame(double frameStart, int steps, bool clamped)
{
    ++stats_.frames;
    stats_.steps += static_cast<std::uint64_t>(steps);
    stats_.maxStepsPerFrame = std::max(stats_.maxStepsPerFrame, steps);
    if (clamped) {
        ++stats_.clampedFrames;
    }

    const double elapsed = frameStart - stats_.windowStart;
    if (elapsed < 1.0) {
        return;
    }

    std::cout << std::format("{:7.1f} fps | {:5.1f} ticks/s | max {:2} ticks/frame | "
                             "{} clamped | sim {:8.2f} s, wall {:8.2f} s\n",
                             stats_.frames / elapsed, static_cast<double>(stats_.steps) / elapsed,
                             stats_.maxStepsPerFrame, stats_.clampedFrames, sim_.time(),
                             frameStart - startTime_)
              << std::flush;
    stats_ = Stats{.windowStart = frameStart};
}
