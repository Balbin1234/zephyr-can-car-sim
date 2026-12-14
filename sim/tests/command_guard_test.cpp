// Checks for the CAN command fail-safe (core/command_guard.cpp): fresh, valid
// frames pass through; missing, stale or invalid ones are replaced, each
// frame on its own; and the car really stops under the safe values.
//
// Run:  scripts/test.sh      (or: build/sim/command_guard_test)

#include "check.hpp"
#include "core/command_guard.hpp"

#include <format>

namespace {

using test::check;
using test::near;

BusCommands freshCommands()
{
    BusCommands bus;
    bus.steer = {.state = FrameState::Valid, .age = 0.02, .angle = 0.2};
    bus.drive = {.state = FrameState::Valid, .age = 0.02, .throttle = 0.6, .brake = 0.0};
    return bus;
}

void freshCommandsPassThrough()
{
    const GuardedCommand g = guardBusCommands(freshCommands(), -0.1);
    check(g.steerOk && g.driveOk && g.command.steerAngle == 0.2 && g.command.throttle == 0.6 &&
              g.command.brake == 0.0,
          "fresh valid frames pass through unchanged",
          std::format("steer {:.2f}, throttle {:.2f}, brake {:.2f}", g.command.steerAngle,
                      g.command.throttle, g.command.brake));
}

void nothingReceivedMeansSafeStop()
{
    const GuardedCommand g = guardBusCommands(BusCommands{}, 0.15);
    check(!g.steerOk && !g.driveOk && g.command.steerAngle == 0.15 && g.command.throttle == 0.0 &&
              g.command.brake == kSafeStopBrake,
          "no frames yet: hold steering, brake, no throttle",
          std::format("steer {:.2f} (held), throttle {:.2f}, brake {:.2f}", g.command.steerAngle,
                      g.command.throttle, g.command.brake));
}

void timeoutBoundary()
{
    BusCommands onTime     = freshCommands();
    onTime.drive.age       = kCommandTimeout;
    BusCommands late       = freshCommands();
    late.drive.age         = kCommandTimeout + 0.001;
    const GuardedCommand a = guardBusCommands(onTime, 0.0);
    const GuardedCommand b = guardBusCommands(late, 0.0);
    check(a.driveOk && !b.driveOk && b.command.brake == kSafeStopBrake && b.steerOk,
          "DRIVE_CMD times out after 100 ms, steering unaffected",
          std::format("{:.0f} ms ok={}, {:.0f} ms ok={}, steer still ok={}",
                      onTime.drive.age * 1000, a.driveOk, late.drive.age * 1000, b.driveOk,
                      b.steerOk));
}

void invalidFrameIsNotUsed()
{
    BusCommands bus        = freshCommands();
    bus.steer.state        = FrameState::Invalid; // fresh, but carried an invalid marker
    const GuardedCommand g = guardBusCommands(bus, -0.05);
    check(!g.steerOk && g.command.steerAngle == -0.05 && g.driveOk && g.command.throttle == 0.6,
          "an invalid STEER_CMD holds steering, DRIVE_CMD still applies",
          std::format("steer {:.2f} (held), throttle {:.2f}", g.command.steerAngle,
                      g.command.throttle));
}

void safeStopStopsTheCar()
{
    // From 20 m/s with the safe values applied every 10 ms step.
    const VehicleParams params{};
    VehicleState state{.speed = 20.0, .steerAngle = 0.1};
    double t = 0.0;
    while (state.speed > 0.0 && t < 30.0) {
        const GuardedCommand g = guardBusCommands(BusCommands{}, state.steerAngle);
        state                  = stepVehicle(state, g.command, params, 0.01);
        t += 0.01;
    }
    check(state.speed == 0.0 && t < 10.0 && near(state.steerAngle, 0.1, 1e-12),
          "safe stop brings 20 m/s to a standstill, wheels held",
          std::format("stopped after {:.2f} s, steering {:.3f} rad", t, state.steerAngle));
}

} // namespace

int main()
{
    freshCommandsPassThrough();
    nothingReceivedMeansSafeStop();
    timeoutBoundary();
    invalidFrameIsNotUsed();
    safeStopStopsTheCar();
    return test::report();
}
