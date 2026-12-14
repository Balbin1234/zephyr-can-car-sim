#include "can/can_socket.hpp"

#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <system_error>
#include <utility>
#include <vector>

namespace {

[[noreturn]] void throwErrno(const std::string& what)
{
    throw std::system_error(errno, std::generic_category(), what);
}

} // namespace

CanSocket::CanSocket(const std::string& interface)
{
    // SOCK_NONBLOCK: read/write never wait; SOCK_CLOEXEC: not inherited by child processes.
    fd_ = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
    if (fd_ < 0) {
        throwErrno("CAN socket");
    }

    // From here on a throw must close fd_ itself: the destructor doesn't run
    // for a half-built object.
    try {
        const unsigned index = ::if_nametoindex(interface.c_str());
        if (index == 0) {
            throwErrno(interface);
        }

        // Ask the kernel to stamp each frame on arrival (read back in receive()).
        const int on = 1;
        if (::setsockopt(fd_, SOL_SOCKET, SO_TIMESTAMPNS, &on, sizeof on) < 0) {
            throwErrno("SO_TIMESTAMPNS");
        }

        sockaddr_can address{};
        address.can_family  = AF_CAN;
        address.can_ifindex = static_cast<int>(index);
        if (::bind(fd_, reinterpret_cast<const sockaddr*>(&address), sizeof address) < 0) {
            throwErrno("bind " + interface);
        }
    } catch (...) {
        ::close(fd_);
        throw;
    }
}

CanSocket::~CanSocket()
{
    if (fd_ >= 0) {
        ::close(fd_);
    }
}

CanSocket::CanSocket(CanSocket&& other) noexcept : fd_(std::exchange(other.fd_, -1)) {}

CanSocket& CanSocket::operator=(CanSocket&& other) noexcept
{
    if (this != &other) {
        if (fd_ >= 0) {
            ::close(fd_);
        }
        fd_ = std::exchange(other.fd_, -1);
    }
    return *this;
}

void CanSocket::setReceiveFilter(std::span<const canid_t> ids)
{
    // A frame passes a filter when (frame.id & mask) == (filter.id & mask).
    // Masking the ID bits and the extended-frame flag gives "exactly this
    // standard ID".
    std::vector<can_filter> filters;
    for (const canid_t id : ids) {
        filters.push_back({.can_id = id, .can_mask = CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG});
    }
    // An empty list means "receive nothing", which is what ids = {} asks for.
    if (::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(),
                     static_cast<socklen_t>(filters.size() * sizeof(can_filter))) < 0) {
        throwErrno("CAN_RAW_FILTER");
    }
}

CanSocket::SendResult CanSocket::send(const can_frame& frame)
{
    const ssize_t n = ::write(fd_, &frame, sizeof frame);
    if (n == static_cast<ssize_t>(sizeof frame)) {
        return SendResult::Sent;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS)) {
        return SendResult::QueueFull;
    }
    return SendResult::BusGone;
}

std::optional<CanSocket::Received> CanSocket::receive()
{
    Received out{};
    iovec data{.iov_base = &out.frame, .iov_len = sizeof out.frame};
    // Room for the SO_TIMESTAMPNS control message that comes with each frame.
    alignas(cmsghdr) char control[CMSG_SPACE(sizeof(timespec))];
    msghdr message{};
    message.msg_iov        = &data;
    message.msg_iovlen     = 1;
    message.msg_control    = control;
    message.msg_controllen = sizeof control;

    const ssize_t n = ::recvmsg(fd_, &message, 0);
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return std::nullopt;
        }
        throwErrno("CAN receive");
    }
    if (n != static_cast<ssize_t>(sizeof out.frame)) {
        return std::nullopt; // not a classic CAN frame (e.g. CAN FD): ignore it
    }

    for (cmsghdr* c = CMSG_FIRSTHDR(&message); c != nullptr; c = CMSG_NXTHDR(&message, c)) {
        if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPNS) {
            timespec stamp{};
            std::memcpy(&stamp, CMSG_DATA(c), sizeof stamp);
            out.kernelTime =
                std::chrono::seconds(stamp.tv_sec) + std::chrono::nanoseconds(stamp.tv_nsec);
        }
    }
    return out;
}
