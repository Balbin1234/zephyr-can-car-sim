#include "core/command_guard.hpp"

namespace {

bool usable(FrameState state, double age)
{
    return state == FrameState::Valid && age <= kCommandTimeout;
}

} // namespace

GuardedCommand guardBusCommands(const BusCommands& bus, double actualSteerAngle)
{
    GuardedCommand out;
    out.steerOk = usable(bus.steer.state, bus.steer.age);
    out.driveOk = usable(bus.drive.state, bus.drive.age);

    out.command.steerAngle = out.steerOk ? bus.steer.angle : actualSteerAngle;
    out.command.throttle   = out.driveOk ? bus.drive.throttle : 0.0;
    out.command.brake      = out.driveOk ? bus.drive.brake : kSafeStopBrake;
    return out;
}
