#include "can/can_link.hpp"

#include <poll.h>
#include <sys/eventfd.h>
#include <sys/timerfd.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <system_error>
#include <utility>

namespace {

constexpr std::chrono::milliseconds kRetryInterval{
    1000}; // reconnect attempts while the bus is missing

[[noreturn]] void throwErrno(const char* what)
{
    throw std::system_error(errno, std::generic_category(), what);
}

} // namespace

CanLink::CanLink(Config config) : config_(std::move(config))
{
    for (const PeriodicFrame& p : config_.periodicFrames) {
        periodicSlots_.push_back(
            {.schedule = {p.id, std::max(p.periodTicks, 1)}, .frame = std::nullopt});
    }
    for (const canid_t id : config_.receiveIds) {
        receiveSlots_.push_back({.id = id, .last = std::nullopt});
    }

    // CLOCK_MONOTONIC never jumps with wall-clock changes. A periodic timerfd
    // keeps its own schedule: a late wake-up doesn't push later ticks back.
    timerFd_ = ::timerfd_create(CLOCK_MONOTONIC, TFD_NONBLOCK | TFD_CLOEXEC);
    if (timerFd_ < 0) {
        throwErrno("timerfd_create");
    }
    wakeFd_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if (wakeFd_ < 0) {
        ::close(timerFd_);
        throwErrno("eventfd");
    }

    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(config_.tick).count();
    const timespec period{.tv_sec = ns / 1'000'000'000, .tv_nsec = ns % 1'000'000'000};
    const itimerspec schedule{.it_interval = period, .it_value = period};
    if (::timerfd_settime(timerFd_, 0, &schedule, nullptr) < 0) {
        ::close(wakeFd_);
        ::close(timerFd_);
        throwErrno("timerfd_settime");
    }

    thread_ = std::jthread([this](std::stop_token stop) { run(stop); });
}

CanLink::~CanLink()
{
    // poll() only returns when something happens, so wake it up after asking it to stop.
    thread_.request_stop();
    const std::uint64_t one          = 1;
    [[maybe_unused]] const ssize_t n = ::write(wakeFd_, &one, sizeof one);
    thread_.join();
    ::close(wakeFd_);
    ::close(timerFd_);
}

bool CanLink::setPeriodicPayload(const can_frame& frame)
{
    const std::lock_guard lock(mutex_);
    for (PeriodicSlot& slot : periodicSlots_) {
        if (slot.schedule.id == frame.can_id) {
            slot.frame = frame;
            return true;
        }
    }
    return false;
}

std::optional<CanLink::Received> CanLink::latest(canid_t id) const
{
    const std::lock_guard lock(mutex_);
    for (const ReceiveSlot& slot : receiveSlots_) {
        if (slot.id == id) {
            return slot.last;
        }
    }
    return std::nullopt;
}

CanLink::Status CanLink::status() const
{
    const std::lock_guard lock(mutex_);
    return status_;
}

void CanLink::setTickHandler(TickHandler handler)
{
    // Waits for a running call to finish, so the old handler's captures can
    // be destroyed as soon as this returns.
    const std::lock_guard lock(tickMutex_);
    tickHandler_ = std::move(handler);
}

void CanLink::run(std::stop_token stop)
{
    const auto retryTicks =
        static_cast<std::uint64_t>(std::max<std::int64_t>(1, kRetryInterval / config_.tick));
    std::uint64_t tick      = 0;
    std::uint64_t nextRetry = retryTicks;
    connect();

    while (!stop.stop_requested()) {
        pollfd fds[3] = {
            {.fd = wakeFd_, .events = POLLIN, .revents = 0},
            {.fd = timerFd_, .events = POLLIN, .revents = 0},
            {.fd = socket_ ? socket_->fd() : -1, .events = POLLIN, .revents = 0}, // -1: ignored
        };
        if (::poll(fds, 3, -1) < 0) {
            continue; // EINTR: a signal arrived; just wait again
        }
        if (fds[0].revents != 0) {
            break; // the destructor wants us to stop
        }

        if (fds[1].revents & POLLIN) {
            // The timer counts expirations; more than one means we woke up late
            // (the OS ran something else) and missed ticks.
            std::uint64_t expirations = 0;
            if (::read(timerFd_, &expirations, sizeof expirations) == sizeof expirations &&
                expirations > 0) {
                const std::uint64_t previous = tick;
                tick += expirations;
                if (expirations > 1) {
                    const std::lock_guard lock(mutex_);
                    status_.lateTicks += expirations - 1;
                }
                {
                    // Before sending: payloads the handler sets go out this tick.
                    const std::lock_guard lock(tickMutex_);
                    if (tickHandler_) {
                        tickHandler_(expirations);
                    }
                }
                if (socket_) {
                    sendDue(previous, tick);
                } else if (tick >= nextRetry) {
                    connect();
                    nextRetry = tick + retryTicks;
                }
            }
        }

        if (socket_ && (fds[2].revents & (POLLERR | POLLHUP | POLLNVAL))) {
            disconnect(config_.interface + ": socket error");
        } else if (socket_ && (fds[2].revents & POLLIN)) {
            drainSocket();
        }
    }
}

void CanLink::connect()
{
    try {
        CanSocket socket(config_.interface);
        socket.setReceiveFilter(config_.receiveIds);
        socket_ = std::move(socket);
        const std::lock_guard lock(mutex_);
        status_.connected = true;
        status_.error.clear();
    } catch (const std::system_error& e) {
        const std::lock_guard lock(mutex_);
        status_.connected = false;
        status_.error     = e.what(); // e.g. "vcan0: No such device"
    }
}

void CanLink::disconnect(const std::string& why)
{
    socket_.reset();
    const std::lock_guard lock(mutex_);
    status_.connected = false;
    status_.error     = why;
}

void CanLink::sendDue(std::uint64_t previousTick, std::uint64_t tick)
{
    // A frame is due when a multiple of its period lies in (previousTick, tick].
    // After a late wake-up it goes out once, not once per missed period.
    std::vector<can_frame> due;
    {
        const std::lock_guard lock(mutex_);
        for (const PeriodicSlot& slot : periodicSlots_) {
            const auto period = static_cast<std::uint64_t>(slot.schedule.periodTicks);
            if (slot.frame && previousTick / period != tick / period) {
                due.push_back(*slot.frame);
            }
        }
    }

    // Send without holding the mutex, so the main thread never waits on the socket.
    std::uint64_t sent = 0, dropped = 0;
    for (const can_frame& frame : due) {
        switch (socket_->send(frame)) {
        case CanSocket::SendResult::Sent:
            ++sent;
            break;
        case CanSocket::SendResult::QueueFull:
            ++dropped;
            break;
        case CanSocket::SendResult::BusGone:
            disconnect(config_.interface + ": interface is down or gone");
            break;
        }
        if (!socket_) {
            break;
        }
    }
    const std::lock_guard lock(mutex_);
    status_.sent += sent;
    status_.dropped += dropped;
}

void CanLink::drainSocket()
{
    try {
        while (const auto received = socket_->receive()) {
            const auto now = Clock::now();
            const std::lock_guard lock(mutex_);
            ++status_.received;
            for (ReceiveSlot& slot : receiveSlots_) {
                if (slot.id == received->frame.can_id) {
                    slot.last = Received{.frame = received->frame, .at = now};
                }
            }
        }
    } catch (const std::system_error& e) {
        disconnect(e.what());
    }
}
