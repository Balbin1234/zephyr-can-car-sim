#include "can/vehicle_bus.hpp"

#include "car_can.h"

#include <chrono>

namespace {

constexpr auto kTick = VehicleBus::kTick;

int ticks(unsigned periodMs)
{
    return static_cast<int>(std::chrono::milliseconds(periodMs) / kTick);
}

CanLink::Config makeConfig(const std::string& interface)
{
    return {
        .interface      = interface,
        .tick           = kTick,
        .periodicFrames = {{CAR_CAN_ID_CHASSIS, ticks(CAR_CAN_PERIOD_MS_CHASSIS)},
                           {CAR_CAN_ID_LANE, ticks(CAR_CAN_PERIOD_MS_LANE)},
                           {CAR_CAN_ID_LAP, ticks(CAR_CAN_PERIOD_MS_LAP)},
                           {CAR_CAN_ID_CRUISE_SET, ticks(CAR_CAN_PERIOD_MS_CRUISE_SET)}},
        .receiveIds     = {CAR_CAN_ID_STEER_CMD, CAR_CAN_ID_DRIVE_CMD, CAR_CAN_ID_CRUISE_SET},
    };
}

can_frame emptyFrame(canid_t id, unsigned dlc)
{
    can_frame frame{};
    frame.can_id = id;
    frame.len    = static_cast<__u8>(dlc);
    return frame;
}

double secondsSince(CanLink::Clock::time_point then, CanLink::Clock::time_point now)
{
    return std::chrono::duration<double>(now - then).count();
}

// A frame counts as Invalid if it is too short (-1) or any signal is invalid (> 0).
FrameState stateOf(int unpackResult)
{
    return unpackResult == 0 ? FrameState::Valid : FrameState::Invalid;
}

} // namespace

VehicleBus::VehicleBus(const std::string& interface) : link_(makeConfig(interface)) {}

void VehicleBus::publish(const SensorReadings& r)
{
    // Values that don't fit a signal go out as its invalid marker (car_can.c);
    // the receiver sees "invalid" rather than a wrong number.
    can_frame chassis = emptyFrame(CAR_CAN_ID_CHASSIS, CAR_CAN_DLC_CHASSIS);
    const car_can_chassis chassisMsg{.wheel_speed = static_cast<float>(r.wheelSpeed),
                                     .steer_angle = static_cast<float>(r.steerAngle)};
    car_can_chassis_pack(chassis.data, &chassisMsg);
    link_.setPeriodicPayload(chassis);

    can_frame lane = emptyFrame(CAR_CAN_ID_LANE, CAR_CAN_DLC_LANE);
    const car_can_lane laneMsg{.lateral_offset = static_cast<float>(r.lateralOffset),
                               .heading_error  = static_cast<float>(r.headingError),
                               .curvature      = static_cast<float>(r.curvature)};
    car_can_lane_pack(lane.data, &laneMsg);
    link_.setPeriodicPayload(lane);

    can_frame lap = emptyFrame(CAR_CAN_ID_LAP, CAR_CAN_DLC_LAP);
    const car_can_lap lapMsg{.distance = static_cast<float>(r.lapDistance)};
    car_can_lap_pack(lap.data, &lapMsg);
    link_.setPeriodicPayload(lap);
}

BusCommands VehicleBus::commands() const
{
    const auto now = CanLink::Clock::now();
    BusCommands out;

    if (const auto steer = link_.latest(CAR_CAN_ID_STEER_CMD)) {
        car_can_steer_cmd msg{};
        out.steer.state =
            stateOf(car_can_steer_cmd_unpack(&msg, steer->frame.data, steer->frame.len));
        out.steer.age   = secondsSince(steer->at, now);
        out.steer.angle = msg.steer_angle;
    }
    if (const auto drive = link_.latest(CAR_CAN_ID_DRIVE_CMD)) {
        car_can_drive_cmd msg{};
        out.drive.state =
            stateOf(car_can_drive_cmd_unpack(&msg, drive->frame.data, drive->frame.len));
        out.drive.age      = secondsSince(drive->at, now);
        out.drive.throttle = msg.throttle;
        out.drive.brake    = msg.brake;
    }
    return out;
}

void VehicleBus::publishSetpoint(double speed)
{
    can_frame frame = emptyFrame(CAR_CAN_ID_CRUISE_SET, CAR_CAN_DLC_CRUISE_SET);
    const car_can_cruise_set msg{.set_speed = static_cast<float>(speed)};
    car_can_cruise_set_pack(frame.data, &msg);
    link_.setPeriodicPayload(frame);
}

BusSetpoint VehicleBus::setpoint() const
{
    BusSetpoint out;
    if (const auto set = link_.latest(CAR_CAN_ID_CRUISE_SET)) {
        car_can_cruise_set msg{};
        out.state = stateOf(car_can_cruise_set_unpack(&msg, set->frame.data, set->frame.len));
        out.age   = secondsSince(set->at, CanLink::Clock::now());
        out.speed = msg.set_speed;
    }
    return out;
}
