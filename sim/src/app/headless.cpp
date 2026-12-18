#include "app/headless.hpp"

#include "can/car_node.hpp"
#include "core/track.hpp"
#include "core/vehicle.hpp"

#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <format>
#include <iostream>

namespace {

constexpr const char* kCanInterface = "vcan0";

// "ok", or why the fail-safe stepped in.
const char* commandState(FrameState state, bool ok)
{
    if (ok) {
        return "ok";
    }
    return state == FrameState::NeverSeen ? "none"
           : state == FrameState::Invalid ? "invalid"
                                          : "timeout";
}

} // namespace

int runHeadless(const std::optional<CarNode::LaneFault>& laneFault)
{
    // Block SIGINT and SIGTERM before any thread starts (threads inherit the
    // mask), then wait for them with sigtimedwait() below. No signal handler,
    // so no async-signal-safety rules to follow.
    sigset_t stopSignals;
    sigemptyset(&stopSignals);
    sigaddset(&stopSignals, SIGINT);
    sigaddset(&stopSignals, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &stopSignals, nullptr);

    CarNode car(VehicleParams{}, makeDefaultTrack(), kCanInterface, /*canMode=*/true);
    std::cout << std::format("headless: the car runs on {} in CAN mode, CRUISE_SET from the bus; "
                             "Ctrl+C stops it\n",
                             car.interface())
              << std::flush;
    if (laneFault) {
        car.setLaneFault(*laneFault);
        std::cout << std::format("headless: LANE invalid from {:.1f} s for {:.1f} s\n",
                                 laneFault->at, laneFault->duration)
                  << std::flush;
    }

    std::uint32_t reportedLap = 0;
    while (true) {
        const timespec oneSecond{.tv_sec = 1, .tv_nsec = 0};
        const int signal = sigtimedwait(&stopSignals, nullptr, &oneSecond);
        if (signal == SIGINT || signal == SIGTERM) {
            std::cout << "headless: stopping\n";
            return EXIT_SUCCESS;
        }

        const CarNode::Snapshot s     = car.snapshot();
        const CanLink::Status bus     = car.busStatus();
        const LapTracker::Stats& laps = s.laps;
        if (laps.last && laps.last->number != reportedLap) {
            reportedLap = laps.last->number;
            std::cout << std::format("lap {}: {:.2f} s, worst lane error {:.2f} m, rms {:.2f} m\n",
                                     laps.last->number, laps.last->time, laps.last->maxLaneError,
                                     laps.last->rmsLaneError);
        }
        std::cout << std::format("t {:7.1f} s | {:5.1f} km/h | lane {:+.2f} m | lap {} {:5.1f} s | "
                                 "STEER_CMD {} DRIVE_CMD {} | {}{}\n",
                                 s.simTime, s.current.speed * 3.6, laps.laneError, laps.lap,
                                 laps.lapTime,
                                 commandState(s.busCommands.steer.state, s.guarded.steerOk),
                                 commandState(s.busCommands.drive.state, s.guarded.driveOk),
                                 bus.connected ? car.interface() : "CAN: " + bus.error,
                                 s.laneFault ? " | LANE FAULT" : "")
                  << std::flush;
    }
}
