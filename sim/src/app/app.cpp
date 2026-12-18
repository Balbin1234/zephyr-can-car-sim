// glad must come before anything that could pull in OpenGL headers.
#include <glad/gl.h>

#include "app/app.hpp"

#include "platform/keyboard.hpp"
#include "render/car_view.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <format>
#include <iostream>
#include <thread>
#include <vector>

namespace {

constexpr int kWindowWidth  = 1280;
constexpr int kWindowHeight = 720;

constexpr double kTargetFrameTime = 1.0 / 60.0; // [s] frame cap when vsync is unavailable

constexpr double kPixelsPerMeter = 20.0; // camera zoom: 64 m x 36 m visible at 1280x720

constexpr const char* kCanInterface = "vcan0";

// Cruise-control buttons: one press = 5 km/h, up to 150 km/h.
constexpr double kSetpointStep = 5.0 / 3.6;   // [m/s]
constexpr double kMaxSetpoint  = 150.0 / 3.6; // [m/s]

// A CRUISE_SET from another node counts for the plot while it is younger
// than this (5 missed frames at 10 Hz).
constexpr double kSetpointTimeout = 0.5; // [s]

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

App::App(const Options& options)
    : window_("Car Sim", kWindowWidth, kWindowHeight), hud_(window_.handle(), window_.glContext()),
      car_(VehicleParams{}, makeDefaultTrack(), kCanInterface, options.startInCanMode),
      trackView_(car_.track()), canMode_(options.startInCanMode), hmi_(options.hmi),
      screenshotAt_(options.screenshotAt), record_(options.record)
{
    if (hmi_) {
        // CRUISE_SET goes out from now on: 0 m/s unless --cruise says otherwise.
        setpoint_ = std::clamp(options.cruise, 0.0, kMaxSetpoint);
        car_.setSetpoint(setpoint_);
    }
    if (options.laneFault) {
        car_.setLaneFault(*options.laneFault);
    }

    if (!window_.setVsync(true)) {
        capFrameRate_ = true;
        std::cout << "vsync not available: capping at 60 fps\n";
    }

    // The framebuffer can differ from the window size (display scaling), so ask for it.
    camera_.pixelsPerMeter = kPixelsPerMeter;
    setViewport(window_.framebufferSize());

    std::cout << "drive: Up/W throttle | Down/S brake | Left/A, Right/D steer\n"
              << "keys:  C keyboard/CAN driving | +/- cruise set speed, 0 zero"
              << (hmi_ ? "" : " (off: --no-hmi)") << " | Esc quit | F10 screenshot | "
              << "F11 toggle frame cap | " << "F12 stall physics 1 s (tests the catch-up cap)\n";
}

void App::run()
{
    stats_.windowStart = nowSeconds();

    while (running_) {
        const double frameStart = nowSeconds();

        handleEvents(); // also updates SDL's key state
        const CarNode::Snapshot snapshot = car_.snapshot();
        history_.add({
            .time     = snapshot.simTime,
            .setpoint = activeSetpoint(snapshot).value_or(NAN),
            .speed    = snapshot.current.speed,
            .throttle = snapshot.command.throttle,
            .brake    = snapshot.command.brake,

            .laneError    = snapshot.laps.laneError,
            .headingError = headingError(snapshot.current.heading, snapshot.onTrack.heading),
            .steerRequest = snapshot.command.steerAngle,
            .steerActual  = snapshot.current.steerAngle,
            .steerRoad    = std::atan(car_.params().wheelbase * snapshot.onTrack.curvature),
        });
        // The keys are sampled once per frame; the car's loop uses that
        // command for every step until the next frame (sample-and-hold).
        car_.setKeyboardCommand(readKeyboardCommand(snapshot.current, car_.params()));
        render(snapshot);
        if (screenshotAt_ && secondsSince(car_.startedAt()) >= *screenshotAt_) {
            screenshotAt_.reset();
            screenshotRequested_ = true;
        }
        if (screenshotRequested_) {
            screenshotRequested_ = false;
            saveScreenshot(); // the finished frame, before it's swapped away
        }
        if (record_) {
            captureFrame();
        }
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
    case SDLK_EQUALS: // the + key on US/UK layouts without Shift
    case SDLK_PLUS:
    case SDLK_KP_PLUS:
        changeSetpoint(+kSetpointStep);
        break;
    case SDLK_MINUS:
    case SDLK_KP_MINUS:
        changeSetpoint(-kSetpointStep);
        break;
    case SDLK_0:
    case SDLK_KP_0:
        changeSetpoint(-setpoint_);
        break;
    case SDLK_F10:
        screenshotRequested_ = true;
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

void App::changeSetpoint(double delta)
{
    if (!hmi_) {
        std::cout << "HMI off (--no-hmi): the set speed comes from the bus\n";
        return;
    }
    setpoint_ = std::clamp(setpoint_ + delta, 0.0, kMaxSetpoint);
    car_.setSetpoint(setpoint_);
    std::cout << std::format("cruise set speed {:.0f} km/h\n", setpoint_ * 3.6);
}

// What the ECU is told to hold: our own HMI's value, or a fresh, valid
// CRUISE_SET from another node.
std::optional<double> App::activeSetpoint(const CarNode::Snapshot& snapshot) const
{
    if (snapshot.hmiSetpoint) {
        return snapshot.hmiSetpoint;
    }
    const BusSetpoint& bus = snapshot.busSetpoint;
    if (bus.state == FrameState::Valid && bus.age < kSetpointTimeout) {
        return bus.speed;
    }
    return std::nullopt;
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
        .laneMargin    = laneMargin(car_.track().width(), car_.params().width),
        .laps          = snapshot.laps,
        .cruise =
            {
                .hmi      = hmi_,
                .setpoint = activeSetpoint(snapshot),
                .bus      = snapshot.busSetpoint,
            },
        .history = &history_,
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

namespace {

// Reads the frame just drawn (scene + HUD, in the back buffer) and writes it
// to `path` as a PNG. On failure, SDL_GetError() says why.
bool saveFramePng(glm::ivec2 size, const std::filesystem::path& path)
{
    const auto rowBytes = static_cast<std::size_t>(size.x) * 4;
    std::vector<std::uint8_t> pixels(rowBytes * static_cast<std::size_t>(size.y));
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, size.x, size.y, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());

    // OpenGL's first row is the bottom one; an image file's is the top one.
    std::vector<std::uint8_t> flipped(pixels.size());
    for (int y = 0; y < size.y; ++y) {
        std::copy_n(&pixels[static_cast<std::size_t>(size.y - 1 - y) * rowBytes], rowBytes,
                    &flipped[static_cast<std::size_t>(y) * rowBytes]);
    }

    std::error_code error;
    std::filesystem::create_directories(path.parent_path(), error);

    // RGBA32: the bytes in memory are R, G, B, A, as glReadPixels wrote them.
    SDL_Surface* surface = SDL_CreateSurfaceFrom(size.x, size.y, SDL_PIXELFORMAT_RGBA32,
                                                 flipped.data(), static_cast<int>(rowBytes));
    const bool saved     = surface != nullptr && SDL_SavePNG(surface, path.c_str());
    SDL_DestroySurface(surface); // fine with nullptr
    return saved;
}

} // namespace

// F10 / --screenshot: the frame just drawn, to build/screenshots/.
void App::saveScreenshot()
{
    const std::filesystem::path dir = "build/screenshots";
    // Local time in the name (std::format of a system_clock time would be UTC).
    const std::time_t now = std::time(nullptr);
    std::tm local{};
    localtime_r(&now, &local);
    char name[64];
    std::strftime(name, sizeof name, "car_sim-%Y%m%d-%H%M%S.png", &local);
    const auto path = dir / name;

    if (saveFramePng(window_.framebufferSize(), path)) {
        std::cout << "screenshot: " << path.string() << '\n';
    } else {
        std::cout << "screenshot failed: " << SDL_GetError() << '\n';
    }
}

// --record: saves the frame just drawn whenever the next 1/fps slot is due,
// named by its time since the first one (frame-00012-000800ms.png), so the
// GIF can play at the pace it was recorded even if a save ran late and a
// slot was skipped. Quits the app after the last one.
void App::captureFrame()
{
    const double t = secondsSince(car_.startedAt()) - record_->at;
    if (t < recordSlot_ / record_->fps) {
        return; // not yet (also before `at`, where t < 0)
    }
    if (t >= record_->duration) {
        std::cout << std::format("record: {} frames in build/record/, quitting\n", recordFrames_);
        record_.reset();
        running_ = false;
        return;
    }

    const auto ms   = static_cast<long>(std::lround(t * 1000.0));
    const auto path = std::filesystem::path("build/record") /
                      std::format("frame-{:05}-{:06}ms.png", recordFrames_, ms);
    if (!saveFramePng(window_.framebufferSize(), path)) {
        std::cout << "record failed: " << SDL_GetError() << '\n';
        record_.reset();
        running_ = false;
        return;
    }
    ++recordFrames_;
    recordSlot_ = static_cast<int>(std::floor(t * record_->fps)) + 1;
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
