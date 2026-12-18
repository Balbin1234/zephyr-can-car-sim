#include "can/car_node.hpp"

#include <algorithm>
#include <cmath>
#include <thread>
#include <utility>

CarNode::CarNode(const VehicleParams& params, Track track, const std::string& interface,
                 bool canMode)
    : startedAt_(Clock::now()), sim_(params, std::move(track)),
      laps_(sim_.track().length(), rightLaneCentre(sim_.track().width())), canMode_(canMode),
      steppedAt_(startedAt_), bus_(interface)
{
    bus_.setTickHandler([this](std::uint64_t ticks) { tick(ticks); });
}

CarNode::~CarNode()
{
    // Waits for a running tick; bus_ (declared last) would stop it anyway,
    // this just doesn't rely on member order.
    bus_.setTickHandler({});
}

void CarNode::setKeyboardCommand(const VehicleCommand& command)
{
    const std::lock_guard lock(mutex_);
    keyboardCommand_ = command;
}

void CarNode::setCanMode(bool canMode)
{
    const std::lock_guard lock(mutex_);
    canMode_ = canMode;
}

void CarNode::setSetpoint(double speed)
{
    const std::lock_guard lock(mutex_);
    hmiSetpoint_ = speed;
}

void CarNode::setLaneFault(const LaneFault& fault)
{
    const std::lock_guard lock(mutex_);
    laneFault_ = fault;
}

CarNode::Snapshot CarNode::snapshot() const
{
    const std::lock_guard lock(mutex_);
    return {
        .previous     = sim_.previous(),
        .current      = sim_.current(),
        .command      = sim_.lastCommand(),
        .onTrack      = sim_.trackPosition(),
        .busCommands  = busCommands_,
        .guarded      = guarded_,
        .hmiSetpoint  = hmiSetpoint_,
        .busSetpoint  = busSetpoint_,
        .laps         = laps_.stats(),
        .canMode      = canMode_,
        .laneFault    = laneFaultActive_,
        .simTime      = sim_.time(),
        .steps        = sim_.tickCount(),
        .skippedSteps = skippedSteps_,
        .steppedAt    = steppedAt_,
    };
}

void CarNode::stall(std::chrono::milliseconds duration)
{
    stallMs_ = duration.count();
}

void CarNode::tick(std::uint64_t ticks)
{
    if (const std::int64_t ms = stallMs_.exchange(0); ms > 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    }

    // Decoding locks the link, not us; do it before taking our lock.
    const BusCommands busCommands = bus_.commands();
    const BusSetpoint busSetpoint = bus_.setpoint();
    const auto steps              = std::min<std::uint64_t>(ticks, kMaxCatchUpSteps);

    SensorReadings readings;
    std::optional<double> hmiSetpoint;
    {
        const std::lock_guard lock(mutex_);
        // The fail-safe always runs, so the HUD can show its verdict in
        // keyboard mode too; it only drives the car in CAN mode.
        guarded_                     = guardBusCommands(busCommands, sim_.current().steerAngle);
        busCommands_                 = busCommands;
        busSetpoint_                 = busSetpoint;
        hmiSetpoint                  = hmiSetpoint_;
        const VehicleCommand command = canMode_ ? guarded_.command : keyboardCommand_;
        for (std::uint64_t i = 0; i < steps; ++i) {
            sim_.step(command, kDt);
            laps_.update(sim_.time(), sim_.trackPosition());
        }
        skippedSteps_ += ticks - steps;
        steppedAt_ = Clock::now();

        const VehicleState& car   = sim_.current();
        const TrackPosition& road = sim_.trackPosition();
        readings                  = {
                             .wheelSpeed    = car.speed,
                             .steerAngle    = car.steerAngle,
                             .lateralOffset = road.lateralOffset,
                             .headingError  = headingError(car.heading, road.heading),
                             .curvature     = road.curvature,
                             .lapDistance   = road.distance,
        };

        // Injected fault: NAN packs as the invalid marker.
        const double t = sim_.time();
        laneFaultActive_ =
            laneFault_ && t >= laneFault_->at && t < laneFault_->at + laneFault_->duration;
        if (laneFaultActive_) {
            readings.lateralOffset = NAN;
            readings.headingError  = NAN;
            readings.curvature     = NAN;
        }
    }
    // Sent right after this handler returns, in this same tick.
    bus_.publish(readings);
    if (hmiSetpoint) {
        bus_.publishSetpoint(*hmiSetpoint);
    }
}
