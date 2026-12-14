#pragma once

#include "can/can_socket.hpp"

#include <linux/can.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

// The simulator's connection to the CAN bus: one background thread that
// sends frames at fixed rates and collects the frames other nodes send.
//
// Why a thread: the main loop runs at 60 fps, so it can't put a 100 Hz frame
// on the bus every 10 ms. The thread wakes on a 10 ms timer (a timerfd, which
// doesn't drift) and on incoming frames, using poll(); the main loop never
// blocks on the bus.
//
// The link knows nothing about what the bytes mean. The caller hands it
// ready-made frames with setPeriodicPayload() and reads raw frames with latest();
// encoding and decoding happen outside, in the caller's thread. Each call
// holds a mutex only long enough to copy one frame.
//
// A tick handler (setTickHandler) runs on the link's thread at every timer
// tick, just before the due frames go out. Work that must keep the bus's
// pace goes there, like the sim's physics step: a payload set in the handler
// is sent in the same tick.
//
// If the interface is missing (vcan0 not set up yet) or disappears, the link
// keeps running and retries about once a second; status() says what's wrong.
class CanLink {
public:
    using Clock = std::chrono::steady_clock;

    struct PeriodicFrame {
        canid_t id;      // standard 11-bit ID
        int periodTicks; // send every periodTicks timer ticks, >= 1
    };

    struct Config {
        std::string interface = "vcan0";
        std::chrono::milliseconds tick{10};
        std::vector<PeriodicFrame> periodicFrames; // frames this node sends periodically
        std::vector<canid_t> receiveIds;           // the only IDs it listens to
    };

    explicit CanLink(Config config); // starts the thread; throws std::system_error only
                                     // if the OS can't create a timer or thread
    ~CanLink(); // stops and joins the thread
    CanLink(const CanLink&)            = delete;
    CanLink& operator=(const CanLink&) = delete;

    // The payload to send from now on for the periodic frame with
    // frame.can_id. A periodic frame stays silent until it gets its first
    // payload. Returns false if the ID isn't in Config::periodicFrames.
    bool setPeriodicPayload(const can_frame& frame);

    struct Received {
        can_frame frame;
        Clock::time_point at; // when the link read it from the socket
    };
    // The most recent frame with this ID, or nullopt if none has arrived since start.
    std::optional<Received> latest(canid_t id) const;

    struct Status {
        bool connected = false;
        std::string error; // why not connected, e.g. "vcan0: No such device"
        std::uint64_t sent      = 0; // frames written to the socket
        std::uint64_t received  = 0; // frames read (only the IDs in Config::receiveIds)
        std::uint64_t dropped   = 0; // sends refused because the queue was full
        std::uint64_t lateTicks = 0; // timer ticks the thread woke up too late for
    };
    Status status() const;

    // Called on the link's thread at every timer wake-up, before the due
    // frames are sent, with the number of ticks since the last call: 1, or
    // more after a late wake-up. Runs whether or not the bus is connected.
    // It may call setPeriodicPayload() and latest(), but not
    // setTickHandler(). Pass {} to remove it; setTickHandler() returns only
    // once no call to the old handler is still running.
    using TickHandler = std::function<void(std::uint64_t ticks)>;
    void setTickHandler(TickHandler handler);

    const std::string& interface() const { return config_.interface; }

private:
    void run(std::stop_token stop);
    void connect();
    void disconnect(const std::string& why);
    void sendDue(std::uint64_t previousTick, std::uint64_t tick);
    void drainSocket();

    struct PeriodicSlot {
        PeriodicFrame schedule;
        std::optional<can_frame> frame;
    };
    struct ReceiveSlot {
        canid_t id;
        std::optional<Received> last;
    };

    const Config config_;
    int timerFd_ = -1; // fires every tick
    int wakeFd_  = -1; // eventfd: wakes poll() when the destructor wants the thread to stop
    std::optional<CanSocket> socket_; // touched only by the thread

    std::mutex tickMutex_; // held while the handler runs
    TickHandler tickHandler_;

    mutable std::mutex mutex_; // guards everything below
    std::vector<PeriodicSlot> periodicSlots_;
    std::vector<ReceiveSlot> receiveSlots_;
    Status status_;

    std::jthread thread_; // last member: started after, and joined before, the rest is destroyed
};
