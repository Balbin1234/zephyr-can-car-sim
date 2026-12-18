// Checks for the sim's CAN node (can/vehicle_bus.cpp) on a real vcan0, with
// a second socket playing the ECU: sensor frames go out with the right IDs,
// lengths, rates and values; command frames come back as BusCommands, and
// invalid or short ones are flagged. The cruise set speed (CRUISE_SET) goes
// out at 10 Hz once set, and one from another node is decoded.
//
// Needs vcan0 (scripts/vcan-up.sh); reports SKIP (exit 77) without it.
// Don't run the simulator at the same time: it sends the same IDs.
//
// Run:  scripts/test.sh      (or: build/sim/vehicle_bus_test)

#include "can/can_socket.hpp"
#include "can/vehicle_bus.hpp"
#include "car_can.h"
#include "check.hpp"

#include <net/if.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <map>
#include <thread>

namespace {

using namespace std::chrono_literals;
using test::check;
using test::near;

constexpr const char* kInterface = "vcan0";

can_frame frameOf(canid_t id, std::initializer_list<std::uint8_t> bytes)
{
    can_frame f{};
    f.can_id = id;
    f.len    = static_cast<__u8>(bytes.size());
    std::copy(bytes.begin(), bytes.end(), f.data);
    return f;
}

void nothingReceivedYet()
{
    const VehicleBus bus(kInterface);
    const BusCommands c = bus.commands();
    check(c.steer.state == FrameState::NeverSeen && c.drive.state == FrameState::NeverSeen,
          "a fresh bus has seen no commands", "both NeverSeen");
}

void sensorsGoOutAtTheirRates()
{
    CanSocket ecu(kInterface);
    const canid_t ids[] = {CAR_CAN_ID_CHASSIS, CAR_CAN_ID_LANE, CAR_CAN_ID_LAP};
    ecu.setReceiveFilter(ids);

    VehicleBus bus(kInterface);
    bus.publish({.wheelSpeed    = 12.34,
                 .steerAngle    = -0.1,
                 .lateralOffset = -1.75,
                 .headingError  = 0.0123,
                 .curvature     = -0.0625,
                 .lapDistance   = 443.2});

    std::map<canid_t, int> count;
    std::map<canid_t, can_frame> last;
    const auto end = std::chrono::steady_clock::now() + 1000ms;
    while (std::chrono::steady_clock::now() < end) {
        while (const auto r = ecu.receive()) {
            ++count[r->frame.can_id];
            last[r->frame.can_id] = r->frame;
        }
        std::this_thread::sleep_for(1ms);
    }

    check(std::abs(count[CAR_CAN_ID_CHASSIS] - 100) <= 2 &&
              std::abs(count[CAR_CAN_ID_LANE] - 50) <= 2 &&
              std::abs(count[CAR_CAN_ID_LAP] - 10) <= 1,
          "CHASSIS, LANE and LAP at 100, 50 and 10 Hz",
          std::format("in 1 s: {}, {}, {}", count[CAR_CAN_ID_CHASSIS], count[CAR_CAN_ID_LANE],
                      count[CAR_CAN_ID_LAP]));

    // Decode what the "ECU" saw with the shared code: the values must match.
    car_can_chassis chassis{};
    car_can_lane lane{};
    car_can_lap lap{};
    const can_frame& c = last[CAR_CAN_ID_CHASSIS];
    const can_frame& l = last[CAR_CAN_ID_LANE];
    const can_frame& p = last[CAR_CAN_ID_LAP];
    const int bad      = car_can_chassis_unpack(&chassis, c.data, c.len) +
                    car_can_lane_unpack(&lane, l.data, l.len) +
                    car_can_lap_unpack(&lap, p.data, p.len);
    check(bad == 0 && c.len == CAR_CAN_DLC_CHASSIS && l.len == CAR_CAN_DLC_LANE &&
              p.len == CAR_CAN_DLC_LAP && near(chassis.wheel_speed, 12.34, 0.005) &&
              near(chassis.steer_angle, -0.1, 5e-5) && near(lane.lateral_offset, -1.75, 5e-4) &&
              near(lane.heading_error, 0.0123, 5e-5) && near(lane.curvature, -0.0625, 5e-6) &&
              near(lap.distance, 443.2, 0.05),
          "the ECU side decodes the published readings",
          std::format("{:.2f} m/s, {:.4f} rad, {:.3f} m, {:.4f} rad, {:.5f} 1/m, {:.1f} m",
                      chassis.wheel_speed, chassis.steer_angle, lane.lateral_offset,
                      lane.heading_error, lane.curvature, lap.distance));

    // A reading that doesn't fit goes out as the invalid marker.
    bus.publish({.wheelSpeed = NAN, .lapDistance = 10.0});
    std::this_thread::sleep_for(30ms);
    while (ecu.receive()) {
    }
    std::this_thread::sleep_for(15ms);
    can_frame marked{};
    while (const auto r = ecu.receive()) {
        if (r->frame.can_id == CAR_CAN_ID_CHASSIS) {
            marked = r->frame;
        }
    }
    check(marked.data[0] == 0xFF && marked.data[1] == 0xFF, "a NaN wheel speed goes out as FF FF",
          std::format("CHASSIS bytes {:02X} {:02X} {:02X} {:02X}", marked.data[0], marked.data[1],
                      marked.data[2], marked.data[3]));
}

void commandsComeBack()
{
    CanSocket ecu(kInterface);
    const VehicleBus bus(kInterface);
    std::this_thread::sleep_for(30ms); // let the link open its socket

    // 0.2 rad = raw 2000 = 0x07D0; throttle 60 % = raw 120, brake 0.
    ecu.send(frameOf(CAR_CAN_ID_STEER_CMD, {0xD0, 0x07}));
    ecu.send(frameOf(CAR_CAN_ID_DRIVE_CMD, {120, 0}));
    std::this_thread::sleep_for(20ms);
    BusCommands c = bus.commands();
    check(c.steer.state == FrameState::Valid && c.drive.state == FrameState::Valid &&
              near(c.steer.angle, 0.2, 1e-6) && near(c.drive.throttle, 0.6, 1e-6) &&
              c.drive.brake == 0.0 && c.steer.age < 0.05,
          "valid command frames decode with their age",
          std::format("steer {:.4f} rad, throttle {:.3f}, brake {:.3f}, age {:.1f} ms",
                      c.steer.angle, c.drive.throttle, c.drive.brake, c.steer.age * 1000));

    // Invalid markers and a short frame.
    ecu.send(frameOf(CAR_CAN_ID_DRIVE_CMD, {0xFF, 0}));
    ecu.send(frameOf(CAR_CAN_ID_STEER_CMD, {0xD0}));
    std::this_thread::sleep_for(20ms);
    c = bus.commands();
    check(c.drive.state == FrameState::Invalid && c.steer.state == FrameState::Invalid,
          "an invalid marker and a 1-byte STEER_CMD are flagged Invalid",
          std::format("drive {}, steer {}", static_cast<int>(c.drive.state),
                      static_cast<int>(c.steer.state)));

    // And the fail-safe turns that into a safe stop.
    const GuardedCommand g = guardBusCommands(c, 0.05);
    check(!g.steerOk && !g.driveOk && g.command.brake == kSafeStopBrake &&
              g.command.steerAngle == 0.05,
          "invalid commands -> brake, hold steering",
          std::format("throttle {:.2f}, brake {:.2f}, steer {:.2f}", g.command.throttle,
                      g.command.brake, g.command.steerAngle));
}

void setpointGoesOutAndComesIn()
{
    CanSocket ecu(kInterface);
    const canid_t ids[] = {CAR_CAN_ID_CRUISE_SET};
    ecu.setReceiveFilter(ids);

    VehicleBus bus(kInterface);
    std::this_thread::sleep_for(150ms);
    bool silent = true;
    while (ecu.receive()) {
        silent = false;
    }
    check(silent, "no CRUISE_SET before the first publishSetpoint()", "silent");

    bus.publishSetpoint(25.0); // raw 2500 = 0x09C4
    int count = 0;
    can_frame last{};
    const auto end = std::chrono::steady_clock::now() + 1000ms;
    while (std::chrono::steady_clock::now() < end) {
        while (const auto r = ecu.receive()) {
            ++count;
            last = r->frame;
        }
        std::this_thread::sleep_for(1ms);
    }
    check(std::abs(count - 10) <= 1 && last.len == CAR_CAN_DLC_CRUISE_SET && last.data[0] == 0xC4 &&
              last.data[1] == 0x09,
          "CRUISE_SET 25 m/s goes out at 10 Hz as C4 09",
          std::format("{} frames in 1 s, {} bytes {:02X} {:02X}", count, last.len, last.data[0],
                      last.data[1]));

    // Another node's CRUISE_SET (the link doesn't receive its own frames).
    ecu.send(frameOf(CAR_CAN_ID_CRUISE_SET, {0xE8, 0x03})); // 10.00 m/s
    std::this_thread::sleep_for(20ms);
    const BusSetpoint s = bus.setpoint();
    check(s.state == FrameState::Valid && near(s.speed, 10.0, 1e-6) && s.age < 0.05,
          "a CRUISE_SET from another node decodes with its age",
          std::format("state {}, {:.2f} m/s, age {:.1f} ms", static_cast<int>(s.state), s.speed,
                      s.age * 1000));
}

} // namespace

int main()
{
    if (::if_nametoindex(kInterface) == 0) {
        std::cout << "[SKIP] " << kInterface << " not found: run scripts/vcan-up.sh\n";
        return 77;
    }
    nothingReceivedYet();
    sensorsGoOutAtTheirRates();
    commandsComeBack();
    setpointGoesOutAndComesIn();
    return test::report();
}
