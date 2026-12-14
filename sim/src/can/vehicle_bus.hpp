#pragma once

#include "can/can_link.hpp"
#include "core/command_guard.hpp"

#include <chrono>
#include <string>
#include <utility>

// What the car's sensors read right now, in SI units (the sim's side of the
// CHASSIS, LANE and LAP frames).
struct SensorReadings {
    double wheelSpeed    = 0.0; // [m/s]
    double steerAngle    = 0.0; // [rad] actual front-wheel angle, +left
    double lateralOffset = 0.0; // [m] from the centre line, +left
    double headingError  = 0.0; // [rad] car heading - road heading, +left
    double lapDistance   = 0.0; // [m] along the lap
};

// The simulator's node on the car's CAN bus: the message set from
// common/can on top of a CanLink.
//
//   publish()  packs the sensor readings into CHASSIS, LANE and LAP; the
//              link's thread sends them at their periods (100/50/10 Hz).
//   commands() unpacks the latest STEER_CMD and DRIVE_CMD and says how old
//              they are, for the fail-safe in core/command_guard.
//
// Both run on the caller's thread; the link only copies bytes.
class VehicleBus {
public:
    // The link's timer period; every frame's period is a multiple of it.
    static constexpr std::chrono::milliseconds kTick{10};

    explicit VehicleBus(const std::string& interface); // see CanLink for errors

    void publish(const SensorReadings& readings);
    BusCommands commands() const;

    // Runs on the bus thread every kTick (see CanLink::setTickHandler).
    void setTickHandler(CanLink::TickHandler handler) { link_.setTickHandler(std::move(handler)); }

    CanLink::Status status() const { return link_.status(); }
    const std::string& interface() const { return link_.interface(); }

private:
    CanLink link_;
};
