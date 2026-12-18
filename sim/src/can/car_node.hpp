#pragma once

#include "can/vehicle_bus.hpp"
#include "core/command_guard.hpp"
#include "core/lap_tracker.hpp"
#include "core/simulation.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

// The simulated car as a node on the CAN bus, run the way a
// hardware-in-the-loop rig runs its plant model: one loop, every 10 ms, on
// the bus thread's timer (VehicleBus::setTickHandler):
//
//   read the latest commands -> fail-safe -> step the physics -> publish
//   the new sensor readings, which go out in the same tick
//
// So every CHASSIS frame carries a fresh step, and a command frame is applied
// at most one tick after it arrives. The main thread never steps anything: it
// passes in the keyboard command and draws snapshot()s.
//
// If the loop wakes late and has missed ticks, it catches up with one step per
// missed tick, so simulated time keeps pace with wall time. More than
// kMaxCatchUpSteps (0.25 s) at once are skipped instead and counted, so a
// long stall doesn't end in a burst of hundreds of steps.
class CarNode {
public:
    static constexpr double kDt = std::chrono::duration<double>(VehicleBus::kTick).count(); // [s]
    static constexpr int kMaxCatchUpSteps = 25;

    using Clock = CanLink::Clock;

    // Fault injection, to test the ECUs' fail-safes: from `at` seconds of
    // simulated time, for `duration` seconds, LANE goes out with every
    // signal invalid, as if the lane camera were blinded. LANE keeps its
    // rate; only its content is lost.
    struct LaneFault {
        double at       = 0.0; // [s]
        double duration = 0.0; // [s]
    };

    // Everything the main thread needs to draw one frame, copied in one go so
    // it all belongs to the same step.
    struct Snapshot {
        // The last two steps; the renderer interpolates between them.
        VehicleState previous{};
        VehicleState current{};
        VehicleCommand command{};   // what the last step applied
        TrackPosition onTrack{};    // of current
        BusCommands busCommands{};  // the latest command frames, decoded
        GuardedCommand guarded{};   // the fail-safe's verdict on them
        std::optional<double> hmiSetpoint; // [m/s] what our HMI sends; nullopt: it's silent
        BusSetpoint busSetpoint{};  // CRUISE_SET from another node, if any
        LapTracker::Stats laps{};   // lap count and lane error (right-lane centre)
        bool canMode{false};
        bool laneFault{false};      // LANE goes out invalid right now (setLaneFault)
        double simTime{0.0};             // [s] simulated since start
        std::uint64_t steps{0};          // taken since start
        std::uint64_t skippedSteps{0};   // missed ticks beyond the catch-up cap
        Clock::time_point steppedAt{};   // when the last step ran
    };

    // Starts the loop; see CanLink for errors. canMode: the bus drives.
    CarNode(const VehicleParams& params, Track track, const std::string& interface, bool canMode);
    ~CarNode(); // stops the loop before anything it uses goes away
    CarNode(const CarNode&)            = delete;
    CarNode& operator=(const CarNode&) = delete;

    // Used in keyboard mode by every step until the next call (sample-and-hold).
    void setKeyboardCommand(const VehicleCommand& command);
    void setCanMode(bool canMode);

    // The driver's HMI: the cruise set speed [m/s] to send as CRUISE_SET.
    // Silent until the first call; from then on it goes out every 100 ms.
    void setSetpoint(double speed);

    // Replaces any earlier fault. Times are simulated time since the start.
    void setLaneFault(const LaneFault& fault);

    Snapshot snapshot() const;

    // Debug: the next tick sleeps this long first, as if the OS had stalled
    // the thread. Tests the catch-up and its cap.
    void stall(std::chrono::milliseconds duration);

    // These never change after construction, so any thread may read them.
    const VehicleParams& params() const { return sim_.params(); }
    const Track& track() const { return sim_.track(); }
    Clock::time_point startedAt() const { return startedAt_; }

    CanLink::Status busStatus() const { return bus_.status(); }
    const std::string& interface() const { return bus_.interface(); }

private:
    void tick(std::uint64_t ticks); // on the bus thread

    const Clock::time_point startedAt_;
    std::atomic<std::int64_t> stallMs_{0};

    mutable std::mutex mutex_; // guards everything below except bus_
    Simulation sim_;
    LapTracker laps_; // fed after every step
    VehicleCommand keyboardCommand_{};
    bool canMode_ = false;
    BusCommands busCommands_{};
    GuardedCommand guarded_{};
    std::optional<double> hmiSetpoint_;
    BusSetpoint busSetpoint_{};
    std::optional<LaneFault> laneFault_;
    bool laneFaultActive_       = false;
    std::uint64_t skippedSteps_ = 0;
    Clock::time_point steppedAt_;

    VehicleBus bus_; // last: its thread stops before the members above are destroyed
};
