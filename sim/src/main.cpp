#include <SDL3/SDL_main.h> // no-op on Linux; keeps main() portable to Windows/macOS

#include "app/app.hpp"
#include "app/headless.hpp"

#include <cstdio>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <string_view>

// Usage: car_sim [--can] [--no-hmi] | car_sim --headless
//   --can       start with the CAN bus driving instead of the keyboard (C toggles)
//   --no-hmi    don't send CRUISE_SET: another node (e.g. scripts/step-test.sh)
//               plays the driver's cruise-control buttons
//   --headless  no window: just the car on the bus, CAN mode, no HMI
//               (for scripts/lap-check.sh and CI)
//   --cruise <km/h>  the HMI's set speed at start (+/- still change it)
//   --screenshot <s>  save a PNG of the window <s> seconds after start, to
//               build/screenshots/ (F10 does it any time)
//   --record <at>,<for>[,<fps>]  from <at> s after start, save <fps> frames
//               a second (default 15) for <for> s to build/record/, then
//               quit (for scripts/record-gif.sh)
//   --lane-fault <at>,<for>  LANE goes out invalid from <at> s for <for> s
//               (simulated time), to test the steering ECU's fail-safe
int main(int argc, char* argv[])
{
    App::Options options;
    CarNode::LaneFault fault;
    App::Recording record;
    bool headless = false;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        if (arg == "--can") {
            options.startInCanMode = true;
        } else if (arg == "--no-hmi") {
            options.hmi = false;
        } else if (arg == "--headless") {
            headless = true;
        } else if (arg == "--cruise" && i + 1 < argc) {
            options.cruise = std::atof(argv[++i]) / 3.6;
        } else if (arg == "--screenshot" && i + 1 < argc) {
            options.screenshotAt = std::atof(argv[++i]);
        } else if (arg == "--record" && i + 1 < argc &&
                   std::sscanf(argv[i + 1], "%lf,%lf,%lf", &record.at, &record.duration,
                               &record.fps) >= 2 &&
                   record.duration > 0.0 && record.fps > 0.0) {
            options.record = record;
            ++i;
        } else if (arg == "--lane-fault" && i + 1 < argc &&
                   std::sscanf(argv[i + 1], "%lf,%lf", &fault.at, &fault.duration) == 2 &&
                   fault.duration > 0.0) {
            options.laneFault = fault;
            ++i;
        } else {
            std::cerr << "usage: car_sim [--can] [--no-hmi] [--cruise <km/h>] [--screenshot <s>]\n"
                         "               [--record <at>,<for>[,<fps>]] [--lane-fault <at>,<for>]\n"
                         "       car_sim --headless [--lane-fault <at>,<for>]\n";
            return EXIT_FAILURE;
        }
    }

    try {
        if (headless) {
            return runHeadless(options.laneFault);
        }
        App app(options);
        app.run();
    } catch (const std::exception& e) {
        std::cerr << "Fatal: " << e.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
