#pragma once

#include <linux/can.h>

#include <chrono>
#include <optional>
#include <span>
#include <string>

// One SocketCAN raw socket bound to an interface such as vcan0, for classic
// CAN frames (11-bit IDs, up to 8 data bytes).
//
// Non-blocking: send() and receive() return immediately, so a caller can wait
// on fd() with poll() together with other file descriptors.
//
// RAII: the constructor opens and binds the socket, the destructor closes it.
// Move-only, like any owner of an OS handle.
class CanSocket {
public:
    // Throws std::system_error if the interface doesn't exist or the socket
    // can't be opened (the error code says why, e.g. ENODEV).
    explicit CanSocket(const std::string& interface);
    ~CanSocket();
    CanSocket(CanSocket&& other) noexcept;
    CanSocket& operator=(CanSocket&& other) noexcept;
    CanSocket(const CanSocket&)            = delete;
    CanSocket& operator=(const CanSocket&) = delete;

    // Only deliver frames with these exact standard IDs. Without a call to
    // this, every frame on the bus is delivered.
    void setReceiveFilter(std::span<const canid_t> ids);

    // Results of send(), from the kernel's errno.
    enum class SendResult {
        Sent,
        QueueFull, // EAGAIN/ENOBUFS: the frame was dropped, the bus is still fine
        BusGone,   // ENETDOWN/ENODEV/ENXIO: interface down or deleted; reopen later
    };
    SendResult send(const can_frame& frame);

    struct Received {
        can_frame frame;
        std::chrono::nanoseconds kernelTime; // when the kernel received it (CLOCK_REALTIME)
    };
    // The next waiting frame, or nullopt if none is waiting. Throws
    // std::system_error if the socket fails (e.g. the interface went away).
    std::optional<Received> receive();

    int fd() const { return fd_; }

private:
    int fd_ = -1;
};
