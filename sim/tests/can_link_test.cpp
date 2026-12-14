// Checks for the CAN I/O thread (can/can_link.cpp) on a real vcan0: send
// rates measured from kernel timestamps, payload updates, receive filtering,
// and behaviour when the interface is missing.
//
// Needs vcan0 (scripts/vcan-up.sh). Without it the test reports SKIP (exit
// code 77, which CTest shows as "Skipped") instead of failing.
// Uses IDs 0x7A0-0x7B1 so it doesn't clash with the car's message set; still,
// don't run it while something else floods vcan0.
//
// Run:  scripts/test.sh      (or: build/sim/can_link_test)

#include "can/can_link.hpp"
#include "can/can_socket.hpp"
#include "check.hpp"

#include <net/if.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <format>
#include <map>
#include <thread>
#include <vector>

namespace {

using namespace std::chrono_literals;
using test::check;

constexpr const char* kInterface = "vcan0";

can_frame makeFrame(canid_t id, std::uint8_t firstByte)
{
    can_frame f{};
    f.can_id  = id;
    f.len     = 2;
    f.data[0] = firstByte;
    f.data[1] = 0xAB;
    return f;
}

// Receives on its own socket until `duration` has passed.
std::vector<CanSocket::Received> listen(CanSocket& probe, std::chrono::milliseconds duration)
{
    std::vector<CanSocket::Received> frames;
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
        while (const auto r = probe.receive()) {
            frames.push_back(*r);
        }
        std::this_thread::sleep_for(1ms);
    }
    return frames;
}

void missingInterfaceIsReportedNotThrown()
{
    CanLink link({.interface = "vcan_missing", .periodicFrames = {{0x7A0, 1}}, .receiveIds = {}});
    std::this_thread::sleep_for(50ms);
    const CanLink::Status s = link.status();
    check(!s.connected && s.error.find("No such device") != std::string::npos && s.sent == 0,
          "a missing interface is reported in status(), not thrown",
          std::format("connected={}, error=\"{}\"", s.connected, s.error));
}

void periodicFramesKeepTheirRates()
{
    CanSocket probe(kInterface);
    const canid_t ids[] = {0x7A0, 0x7A1, 0x7A2, 0x7A3};
    probe.setReceiveFilter(ids);

    // 10 ms ticks: 0x7A0 every tick (100 Hz), 0x7A1 every 5 (20 Hz), 0x7A2
    // every 10 (10 Hz). 0x7A3 never gets a payload, so it must stay silent.
    CanLink link({.interface      = kInterface,
                  .periodicFrames = {{0x7A0, 1}, {0x7A1, 5}, {0x7A2, 10}, {0x7A3, 1}},
                  .receiveIds     = {}});
    link.setPeriodicPayload(makeFrame(0x7A0, 1));
    link.setPeriodicPayload(makeFrame(0x7A1, 1));
    link.setPeriodicPayload(makeFrame(0x7A2, 1));
    check(!link.setPeriodicPayload(makeFrame(0x123, 1)),
          "setPeriodicPayload refuses an ID that isn't scheduled", "0x123 -> false");

    const auto frames = listen(probe, 2000ms);

    std::map<canid_t, std::vector<double>> stamps; // [ms] kernel receive times per ID
    for (const auto& r : frames) {
        stamps[r.frame.can_id].push_back(
            std::chrono::duration<double, std::milli>(r.kernelTime).count());
    }

    const std::pair<canid_t, double> expected[] = {{0x7A0, 10.0}, {0x7A1, 50.0}, {0x7A2, 100.0}};
    for (const auto& [id, period] : expected) {
        const auto& t = stamps[id];
        double worst  = 0.0;
        for (std::size_t i = 1; i < t.size(); ++i) {
            worst = std::max(worst, std::abs((t[i] - t[i - 1]) - period));
        }
        const double mean =
            t.size() > 1 ? (t.back() - t.front()) / static_cast<double>(t.size() - 1) : 0;
        const double count = 2000.0 / period;
        check(std::abs(static_cast<double>(t.size()) - count) <= 2 &&
                  std::abs(mean - period) < 0.05 && worst < 3.0,
              std::format("0x{:03X} every {:.0f} ms", id, period),
              std::format(
                  "{} frames in 2 s (expected ~{:.0f}), mean {:.3f} ms, worst jitter {:.3f} ms",
                  t.size(), count, mean, worst));
    }
    check(stamps[0x7A3].empty(), "a periodic frame without a payload stays silent",
          std::format("0x7A3 seen {} times", stamps[0x7A3].size()));

    const CanLink::Status s = link.status();
    check(s.connected && s.dropped == 0, "link connected, nothing dropped",
          std::format("sent {}, dropped {}, late ticks {}", s.sent, s.dropped, s.lateTicks));
}

void newPayloadGoesOutNextPeriod()
{
    CanSocket probe(kInterface);
    const canid_t ids[] = {0x7A0};
    probe.setReceiveFilter(ids);

    CanLink link({.interface = kInterface, .periodicFrames = {{0x7A0, 1}}, .receiveIds = {}});
    link.setPeriodicPayload(makeFrame(0x7A0, 1));
    std::this_thread::sleep_for(50ms);
    while (probe.receive()) {
    } // throw away the old payload

    link.setPeriodicPayload(makeFrame(0x7A0, 2));
    const auto after = listen(probe, 30ms);
    const bool ok    = !after.empty() && std::all_of(after.begin(), after.end(), [](const auto& r) {
        return r.frame.data[0] == 2;
    });
    check(ok, "a new payload replaces the old one from the next tick",
          std::format("{} frames in 30 ms, first byte {}", after.size(),
                      after.empty() ? -1 : after.front().frame.data[0]));
}

void receivesOnlySubscribedIds()
{
    CanSocket probe(kInterface);
    CanLink link({.interface = kInterface, .periodicFrames = {}, .receiveIds = {0x7B0}});
    std::this_thread::sleep_for(30ms); // let the thread open its socket

    can_frame wanted = makeFrame(0x7B0, 0x42);
    can_frame other  = makeFrame(0x7B1, 0x43);
    probe.send(other);
    const auto sentAt = CanLink::Clock::now();
    probe.send(wanted);
    std::this_thread::sleep_for(20ms);

    const auto got    = link.latest(0x7B0);
    const auto other_ = link.latest(0x7B1);
    const auto delay =
        got ? std::chrono::duration<double, std::milli>(got->at - sentAt).count() : -1.0;
    check(got && got->frame.data[0] == 0x42 && got->frame.len == 2 && delay >= 0 && delay < 5.0,
          "a subscribed frame shows up in latest()",
          std::format("found={}, first byte 0x{:02X}, picked up after {:.3f} ms", got.has_value(),
                      got ? got->frame.data[0] : 0, delay));
    check(!other_ && link.status().received == 1, "other IDs are filtered out by the kernel",
          std::format("0x7B1 found={}, frames received {}", other_.has_value(),
                      link.status().received));
}

} // namespace

int main()
{
    missingInterfaceIsReportedNotThrown();
    if (::if_nametoindex(kInterface) == 0) {
        std::cout << "[SKIP] " << kInterface << " not found: run scripts/vcan-up.sh\n";
        return test::failures == 0 ? 77 : 1;
    }
    periodicFramesKeepTheirRates();
    newPayloadGoesOutNextPeriod();
    receivesOnlySubscribedIds();
    return test::report();
}
