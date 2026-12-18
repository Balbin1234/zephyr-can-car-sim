// Checks for the car's 10 ms loop (can/car_node.cpp) on a real vcan0, with a
// second socket playing the ECU:
//   - physics keeps pace with wall time: 100 steps per second
//   - every CHASSIS frame carries a new step (no repeats while the car moves)
//   - a command frame takes effect on the bus within one tick
//   - missed ticks are caught up, but at most 0.25 s of them at once
//   - an injected LANE fault blinds LANE for exactly its window
//
// Needs vcan0 (scripts/vcan-up.sh); reports SKIP (exit 77) without it.
// Don't run the simulator at the same time: it sends the same IDs.
//
// Run:  scripts/test.sh      (or: build/sim/car_node_test)

#include "can/can_socket.hpp"
#include "can/car_node.hpp"
#include "car_can.h"
#include "check.hpp"

#include <net/if.h>

#include <algorithm>
#include <chrono>
#include <format>
#include <optional>
#include <thread>
#include <vector>

namespace {

using namespace std::chrono_literals;
using test::check;
using test::near;
using Clock = CarNode::Clock;

constexpr const char* kInterface = "vcan0";

constexpr VehicleCommand kFullThrottle{.throttle = 1.0, .brake = 0.0, .steerAngle = 0.0};

double secondsSince(Clock::time_point then)
{
    return std::chrono::duration<double>(Clock::now() - then).count();
}

// How far simulated time is behind wall time right now [s].
double lag(const CarNode& car)
{
    const CarNode::Snapshot s = car.snapshot();
    return secondsSince(car.startedAt()) - s.simTime;
}

CarNode makeCar(bool canMode)
{
    return CarNode(VehicleParams{}, makeDefaultTrack(), kInterface, canMode);
}

CanSocket listenTo(canid_t id)
{
    CanSocket socket(kInterface);
    const canid_t ids[] = {id};
    socket.setReceiveFilter(ids);
    return socket;
}

// The next CHASSIS wheel speed in raw units (0.01 m/s), waiting up to `timeout`.
std::optional<int> nextSpeedRaw(CanSocket& ecu, std::chrono::milliseconds timeout)
{
    const auto end = Clock::now() + timeout;
    while (Clock::now() < end) {
        if (const auto r = ecu.receive()) {
            return r->frame.data[0] | (r->frame.data[1] << 8);
        }
        std::this_thread::sleep_for(100us);
    }
    return std::nullopt;
}

void keepsPaceWithWallTime()
{
    const CarNode car = makeCar(false);
    std::this_thread::sleep_for(1000ms);
    const CarNode::Snapshot s = car.snapshot();
    const double behind       = lag(car);
    check(s.steps >= 98 && s.steps <= 101 && behind >= 0.0 && behind < 0.02 && s.skippedSteps == 0,
          "100 steps per second, simulated time = wall time",
          std::format("{} steps in 1 s, sim {:.1f} ms behind wall, {} skipped", s.steps,
                      behind * 1000, s.skippedSteps));
}

void everyChassisFrameIsFresh()
{
    CanSocket ecu = listenTo(CAR_CAN_ID_CHASSIS);
    CarNode car   = makeCar(false);
    car.setKeyboardCommand(kFullThrottle);
    std::this_thread::sleep_for(100ms); // under way
    while (ecu.receive()) {
    }

    // Accelerating, the speed changes by ~3.5 raw units every step, so a
    // repeated value means a frame went out without a new step.
    std::vector<int> speeds;
    const auto end = Clock::now() + 1000ms;
    while (Clock::now() < end) {
        if (const auto v = nextSpeedRaw(ecu, 50ms)) {
            speeds.push_back(*v);
        }
    }
    int repeats = 0;
    for (std::size_t i = 1; i < speeds.size(); ++i) {
        repeats += speeds[i] == speeds[i - 1] ? 1 : 0;
    }
    const bool increasing = std::is_sorted(speeds.begin(), speeds.end());
    check(speeds.size() >= 98 && repeats == 0 && increasing,
          "every CHASSIS frame carries a new step",
          std::format("{} frames in 1 s, {} repeated, speed {:.2f} -> {:.2f} m/s", speeds.size(),
                      repeats, speeds.empty() ? 0.0 : speeds.front() * 0.01,
                      speeds.empty() ? 0.0 : speeds.back() * 0.01));
}

void commandAppliesWithinOneTick()
{
    CanSocket ecu     = listenTo(CAR_CAN_ID_CHASSIS);
    const CarNode car = makeCar(true); // CAN drives; no commands yet -> safe stop
    std::this_thread::sleep_for(50ms);

    // Each trial: wait until the car stands still, send one full-throttle
    // DRIVE_CMD and time how long until a CHASSIS frame shows it moving.
    // The command is fresh for 100 ms, then the safe stop brakes it again.
    // Sending right after a CHASSIS frame means right after a tick, so this
    // measures the worst case: the command waits almost a full tick.
    can_frame drive{};
    drive.can_id  = CAR_CAN_ID_DRIVE_CMD;
    drive.len     = CAR_CAN_DLC_DRIVE_CMD;
    drive.data[0] = 200; // throttle 100 %
    drive.data[1] = 0;   // brake 0

    std::vector<double> latencies; // [ms]
    for (int trial = 0; trial < 10; ++trial) {
        bool still = false;
        for (int i = 0; i < 200 && !still; ++i) {
            const auto v = nextSpeedRaw(ecu, 50ms);
            still        = v && *v == 0;
        }
        while (ecu.receive()) {
        }
        const auto sent = Clock::now();
        ecu.send(drive);
        while (const auto v = nextSpeedRaw(ecu, 50ms)) {
            if (*v > 0) {
                latencies.push_back(secondsSince(sent) * 1000);
                break;
            }
        }
    }
    const double worst =
        latencies.empty() ? 1e9 : *std::max_element(latencies.begin(), latencies.end());
    double mean = 0.0;
    for (const double l : latencies) {
        mean += l / static_cast<double>(latencies.size());
    }
    // Up to one tick to be read, stepped and sent, plus scheduling slack.
    check(latencies.size() == 10 && worst < 12.0, "a command shows up on the bus within one tick",
          std::format("{} of 10 trials, mean {:.1f} ms, worst {:.1f} ms (tick 10 ms)",
                      latencies.size(), mean, worst));
}

void catchUpIsCapped()
{
    CarNode car = makeCar(false);
    std::this_thread::sleep_for(200ms);

    // 100 ms late: 10 missed ticks, all caught up.
    car.stall(100ms);
    std::this_thread::sleep_for(300ms);
    CarNode::Snapshot s = car.snapshot();
    double behind       = lag(car);
    check(s.skippedSteps == 0 && behind >= 0.0 && behind < 0.02,
          "a 100 ms stall is caught up completely",
          std::format("{} skipped, sim {:.1f} ms behind wall", s.skippedSteps, behind * 1000));

    // 1 s late: 100 missed ticks; 25 are stepped, 75 skipped.
    car.stall(1000ms);
    std::this_thread::sleep_for(1300ms);
    s      = car.snapshot();
    behind = lag(car);
    check(s.skippedSteps >= 73 && s.skippedSteps <= 77 && near(behind, 0.75, 0.03),
          "a 1 s stall: 0.25 s caught up, the rest skipped",
          std::format("{} skipped, sim {:.0f} ms behind wall", s.skippedSteps, behind * 1000));
}

void laneFaultBlindsLane()
{
    CanSocket ecu = listenTo(CAR_CAN_ID_LANE);
    CarNode car   = makeCar(false);
    car.setLaneFault({.at = 0.2, .duration = 0.3});

    // LANE every 20 ms; classify each frame as it comes, in order.
    std::vector<bool> invalid; // true: all three signals invalid
    const auto end = Clock::now() + 800ms;
    while (Clock::now() < end) {
        if (const auto r = ecu.receive()) {
            car_can_lane msg{};
            invalid.push_back(car_can_lane_unpack(&msg, r->frame.data, r->frame.len) == 3);
        } else {
            std::this_thread::sleep_for(100us);
        }
    }
    // Expected: valid, then one run of ~15 invalid (0.3 s), then valid again.
    int runs = 0;
    int bad  = 0;
    for (std::size_t i = 0; i < invalid.size(); ++i) {
        bad += invalid[i] ? 1 : 0;
        runs += invalid[i] && (i == 0 || !invalid[i - 1]) ? 1 : 0;
    }
    const bool framed = !invalid.empty() && !invalid.front() && !invalid.back();
    check(runs == 1 && bad >= 14 && bad <= 16 && framed && invalid.size() >= 38,
          "--lane-fault: LANE invalid for its window, valid before and after",
          std::format("{} LANE frames, {} invalid in {} run(s)", invalid.size(), bad, runs));
}

} // namespace

int main()
{
    if (::if_nametoindex(kInterface) == 0) {
        std::cout << "[SKIP] " << kInterface << " not found: run scripts/vcan-up.sh\n";
        return 77;
    }
    keepsPaceWithWallTime();
    everyChassisFrameIsFresh();
    commandAppliesWithinOneTick();
    catchUpIsCapped();
    laneFaultBlindsLane();
    return test::report();
}
