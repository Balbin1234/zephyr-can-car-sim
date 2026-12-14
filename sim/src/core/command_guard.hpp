#pragma once

#include "core/vehicle.hpp"

// The car's own fail-safe for commands that arrive over CAN.
//
// A command frame only counts while it is valid and fresh. If the ECU stops
// sending (crashed, not started, bus gone) or sends an invalid marker, the
// car falls back to safe values on its own, one frame at a time:
//
//   STEER_CMD missing/stale/invalid -> hold the current wheel angle
//   DRIVE_CMD missing/stale/invalid -> throttle 0, moderate braking
//
// It recovers as soon as valid, fresh frames come back. Real ECUs do the
// same with every input they depend on ("signal timeout -> substitute value").
//
// Part of sim_core: pure logic, no clock (the caller passes ages), no CAN.

constexpr double kCommandTimeout = 0.1; // [s] 5 missed frames at 50 Hz
constexpr double kSafeStopBrake =
    0.3; // [0..1] 2.4 m/s^2 with the default car: firm, not a panic stop

enum class FrameState {
    NeverSeen, // nothing has arrived since the sim started
    Invalid,   // the latest frame was too short or carried an invalid marker
    Valid,
};

// The latest command frames from the bus, already decoded to SI units.
struct BusCommands {
    struct Steer {
        FrameState state = FrameState::NeverSeen;
        double age       = 0.0; // [s] since it arrived (meaningless while NeverSeen)
        double angle     = 0.0; // [rad] requested front-wheel angle, +left
    } steer;
    struct Drive {
        FrameState state = FrameState::NeverSeen;
        double age       = 0.0; // [s]
        double throttle  = 0.0; // [0..1]
        double brake     = 0.0; // [0..1]
    } drive;
};

struct GuardedCommand {
    VehicleCommand command; // what the physics should apply
    bool steerOk = false;   // false: STEER_CMD replaced by "hold"
    bool driveOk = false;   // false: DRIVE_CMD replaced by the safe stop
};

// `actualSteerAngle` is the wheel angle now; holding it means asking for it.
GuardedCommand guardBusCommands(const BusCommands& bus, double actualSteerAngle);
