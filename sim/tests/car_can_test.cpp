// Checks for the CAN message set in common/can (car_can.h / car_can.c) and
// its DBC file. They test the contract, not the implementation:
//
//   - IDs, lengths and periods are the agreed ones; commands outrank sensors,
//     sensors outrank driver inputs
//   - exact bytes for known values: little-endian, two's complement
//   - every signal survives pack -> unpack within half a scaling step
//   - limits: the last valid raw value works, one step beyond is "invalid";
//     NaN, infinity and huge values become the invalid marker without UB
//   - unpack: invalid markers and out-of-range raw values decode to NaN,
//     short frames are refused, bytes past the length are ignored
//   - car.dbc describes the same frames and signals
//
// The C header is used from C++ here, exactly as the simulator will use it.
//
// Run:  scripts/test.sh      (or: build/sim/car_can_test)

#include "car_can.h"
#include "check.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <format>
#include <fstream>
#include <limits>
#include <map>
#include <regex>
#include <string>
#include <vector>

namespace {

using test::check;
using Bytes = std::vector<std::uint8_t>;

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();

std::string hex(const std::uint8_t* data, std::size_t n)
{
    std::string s;
    for (std::size_t i = 0; i < n; ++i) {
        s += std::format("{}{:02X}", i ? " " : "", data[i]);
    }
    return s;
}

bool sameBytes(const std::uint8_t* data, const Bytes& expected)
{
    return std::equal(expected.begin(), expected.end(), data);
}

// ---------------------------------------------------------------------------
// One table row per signal, so the generic checks below can run on all of
// them. `set` puts a value into the message struct, `get` reads it back.

template <typename Msg> struct Signal {
    const char* name;
    float factor;   // physical value of one raw step
    float min, max; // valid physical range (the invalid marker excluded)
    float (*get)(const Msg&);
    void (*set)(Msg&, float);
};

template <typename Msg> struct Frame {
    const char* name;
    int (*pack)(std::uint8_t[8], const Msg*);
    int (*unpack)(Msg*, const std::uint8_t*, std::uint8_t);
    std::uint8_t dlc;
    std::vector<Signal<Msg>> signals;
};

#define SIGNAL(Msg, field, factor, min, max)                                                       \
    Signal<Msg>                                                                                    \
    {                                                                                              \
        #field, factor, min, max, [](const Msg& m) { return m.field; },                            \
            [](Msg& m, float v) { m.field = v; }                                                   \
    }

const Frame<car_can_steer_cmd> kSteerCmd{
    "STEER_CMD",
    car_can_steer_cmd_pack,
    car_can_steer_cmd_unpack,
    CAR_CAN_DLC_STEER_CMD,
    {SIGNAL(car_can_steer_cmd, steer_angle, 0.0001f, -3.2767f, 3.2767f)}};

const Frame<car_can_drive_cmd> kDriveCmd{"DRIVE_CMD",
                                         car_can_drive_cmd_pack,
                                         car_can_drive_cmd_unpack,
                                         CAR_CAN_DLC_DRIVE_CMD,
                                         {SIGNAL(car_can_drive_cmd, throttle, 0.005f, 0.0f, 1.0f),
                                          SIGNAL(car_can_drive_cmd, brake, 0.005f, 0.0f, 1.0f)}};

const Frame<car_can_chassis> kChassis{
    "CHASSIS",
    car_can_chassis_pack,
    car_can_chassis_unpack,
    CAR_CAN_DLC_CHASSIS,
    {SIGNAL(car_can_chassis, wheel_speed, 0.01f, 0.0f, 655.34f),
     SIGNAL(car_can_chassis, steer_angle, 0.0001f, -3.2767f, 3.2767f)}};

const Frame<car_can_lane> kLane{"LANE",
                                car_can_lane_pack,
                                car_can_lane_unpack,
                                CAR_CAN_DLC_LANE,
                                {SIGNAL(car_can_lane, lateral_offset, 0.001f, -32.767f, 32.767f),
                                 SIGNAL(car_can_lane, heading_error, 0.0001f, -3.2767f, 3.2767f),
                                 SIGNAL(car_can_lane, curvature, 0.00001f, -0.32767f, 0.32767f)}};

const Frame<car_can_lap> kLap{"LAP",
                              car_can_lap_pack,
                              car_can_lap_unpack,
                              CAR_CAN_DLC_LAP,
                              {SIGNAL(car_can_lap, distance, 0.1f, 0.0f, 6553.4f)}};

const Frame<car_can_cruise_set> kCruiseSet{
    "CRUISE_SET",
    car_can_cruise_set_pack,
    car_can_cruise_set_unpack,
    CAR_CAN_DLC_CRUISE_SET,
    {SIGNAL(car_can_cruise_set, set_speed, 0.01f, 0.0f, 655.34f)}};

// A message with every signal at a harmless valid value (the middle of its range).
template <typename Msg> Msg midMessage(const Frame<Msg>& f)
{
    Msg m{};
    for (const auto& s : f.signals) {
        s.set(m, std::round(0.5f * (s.min + s.max) / s.factor) * s.factor);
    }
    return m;
}

// ---------------------------------------------------------------------------

void idsLengthsAndPeriods()
{
    struct Row {
        const char* name;
        unsigned id, dlc, period;
        unsigned expectedId, expectedDlc, expectedPeriod;
    };
    const Row rows[] = {
        {"STEER_CMD", CAR_CAN_ID_STEER_CMD, CAR_CAN_DLC_STEER_CMD, CAR_CAN_PERIOD_MS_STEER_CMD,
         0x100, 2, 20},
        {"DRIVE_CMD", CAR_CAN_ID_DRIVE_CMD, CAR_CAN_DLC_DRIVE_CMD, CAR_CAN_PERIOD_MS_DRIVE_CMD,
         0x101, 2, 20},
        {"CHASSIS", CAR_CAN_ID_CHASSIS, CAR_CAN_DLC_CHASSIS, CAR_CAN_PERIOD_MS_CHASSIS, 0x200, 4,
         10},
        {"LANE", CAR_CAN_ID_LANE, CAR_CAN_DLC_LANE, CAR_CAN_PERIOD_MS_LANE, 0x210, 6, 20},
        {"LAP", CAR_CAN_ID_LAP, CAR_CAN_DLC_LAP, CAR_CAN_PERIOD_MS_LAP, 0x220, 2, 100},
        {"CRUISE_SET", CAR_CAN_ID_CRUISE_SET, CAR_CAN_DLC_CRUISE_SET, CAR_CAN_PERIOD_MS_CRUISE_SET,
         0x300, 2, 100},
    };
    for (const Row& r : rows) {
        check(r.id == r.expectedId && r.dlc == r.expectedDlc && r.period == r.expectedPeriod,
              std::format("{}: ID, length and period", r.name),
              std::format("0x{:03X}, {} bytes, {} ms (expected 0x{:03X}, {}, {})", r.id, r.dlc,
                          r.period, r.expectedId, r.expectedDlc, r.expectedPeriod));
    }
    // Lower ID wins arbitration, so the commands must have the lowest IDs.
    const unsigned highestCommand = std::max(CAR_CAN_ID_STEER_CMD, CAR_CAN_ID_DRIVE_CMD);
    const unsigned lowestSensor   = std::min({CAR_CAN_ID_CHASSIS, CAR_CAN_ID_LANE, CAR_CAN_ID_LAP});
    const unsigned highestSensor  = std::max({CAR_CAN_ID_CHASSIS, CAR_CAN_ID_LANE, CAR_CAN_ID_LAP});
    const unsigned lowestInput    = CAR_CAN_ID_CRUISE_SET;
    check(highestCommand < lowestSensor && highestSensor < lowestInput && lowestInput <= 0x7FF,
          "commands outrank sensors, sensors outrank driver inputs, all IDs are 11-bit",
          std::format("commands up to 0x{:03X} < sensors 0x{:03X}..0x{:03X} < inputs from 0x{:03X}",
                      highestCommand, lowestSensor, highestSensor, lowestInput));
}

// Known values -> exact bytes. Little-endian: low byte first. Negative
// values in two's complement: -1000 = 0xFC18 -> [18 FC].
void exactBytes()
{
    auto expect = [](const char* what, const std::uint8_t* data, int result, const Bytes& want) {
        check(result == 0 && sameBytes(data, want), what,
              std::format("got [{}] (result {}), expected [{}]", hex(data, 8), result,
                          hex(want.data(), want.size())));
    };
    std::uint8_t d[8];

    car_can_chassis chassis{.wheel_speed = 12.34f, .steer_angle = -0.1f};
    expect("CHASSIS 12.34 m/s, -0.1 rad -> D2 04 18 FC, rest 0", d,
           car_can_chassis_pack(d, &chassis), {0xD2, 0x04, 0x18, 0xFC, 0, 0, 0, 0});

    // Curvature 1/12 m: the tightest left-hander on the default track.
    car_can_lane lane{.lateral_offset = -1.75f, .heading_error = 0.0123f, .curvature = 0.08333f};
    expect("LANE -1.75 m, 0.0123 rad, 0.08333 1/m -> 2A F9 7B 00 8D 20", d,
           car_can_lane_pack(d, &lane), {0x2A, 0xF9, 0x7B, 0x00, 0x8D, 0x20, 0, 0});

    car_can_lap lap{.distance = 443.2f};
    expect("LAP 443.2 m -> 50 11", d, car_can_lap_pack(d, &lap), {0x50, 0x11, 0, 0, 0, 0, 0, 0});

    car_can_steer_cmd steer{.steer_angle = 0.55f};
    expect("STEER_CMD 0.55 rad -> 7C 15", d, car_can_steer_cmd_pack(d, &steer),
           {0x7C, 0x15, 0, 0, 0, 0, 0, 0});

    car_can_drive_cmd drive{.throttle = 0.5f, .brake = 1.0f};
    expect("DRIVE_CMD 50 %, 100 % -> 64 C8", d, car_can_drive_cmd_pack(d, &drive),
           {0x64, 0xC8, 0, 0, 0, 0, 0, 0});

    car_can_cruise_set cruise{.set_speed = 25.0f};
    expect("CRUISE_SET 25 m/s -> C4 09", d, car_can_cruise_set_pack(d, &cruise),
           {0xC4, 0x09, 0, 0, 0, 0, 0, 0});

    // And the other direction.
    const std::uint8_t in[8] = {0xFE, 0xFF, 0x01, 0x80, 0, 0, 0, 0};
    car_can_chassis out{};
    const int invalid = car_can_chassis_unpack(&out, in, 4);
    check(invalid == 0 && std::abs(out.wheel_speed - 655.34f) < 1e-3f &&
              std::abs(out.steer_angle - -3.2767f) < 1e-6f,
          "unpack FE FF 01 80 -> 655.34 m/s, -3.2767 rad",
          std::format("{:.4f} m/s, {:.5f} rad (result {})", out.wheel_speed, out.steer_angle,
                      invalid));
}

// pack then unpack across each signal's whole range: the error must stay
// within half a scaling step (that's what rounding to nearest gives).
template <typename Msg> void roundTrips(const Frame<Msg>& f)
{
    for (const auto& s : f.signals) {
        double worst = 0.0;
        int failures = 0;
        const int n  = 2000;
        for (int i = 0; i <= n; ++i) {
            const float x = s.min + (s.max - s.min) * static_cast<float>(i) / n;
            Msg in        = midMessage(f);
            s.set(in, x);
            std::uint8_t d[8];
            Msg out{};
            const int packed   = f.pack(d, &in);
            const int unpacked = f.unpack(&out, d, f.dlc);
            const double error = std::abs(static_cast<double>(s.get(out)) - x);
            worst              = std::max(worst, std::isnan(error) ? INFINITY : error);
            failures += (packed != 0 || unpacked != 0);
        }
        // Half a step, plus float rounding of the physical value itself.
        const double allowed = 0.5 * s.factor * 1.001 + 4e-7 * std::max(std::abs(s.min), s.max);
        check(failures == 0 && worst <= allowed, std::format("{}.{} round trip", f.name, s.name),
              std::format("worst error {:.3g} over {} values (allowed {:.3g}), {} flagged invalid",
                          worst, n + 1, allowed, failures));
    }
}

// The last valid value packs fine, one step beyond becomes the invalid
// marker, and anything non-finite or huge does too.
template <typename Msg> void limits(const Frame<Msg>& f)
{
    for (const auto& s : f.signals) {
        std::string detail;
        bool ok      = true;
        auto packOne = [&](float x, int expectInvalid) {
            Msg in = midMessage(f);
            s.set(in, x);
            std::uint8_t d[8];
            Msg out{};
            const int packed   = f.pack(d, &in);
            const int unpacked = f.unpack(&out, d, f.dlc);
            const bool good    = packed == expectInvalid && unpacked == expectInvalid &&
                              (expectInvalid ? std::isnan(s.get(out)) : !std::isnan(s.get(out)));
            if (!good) {
                ok = false;
                detail += std::format(" {} -> pack {}, unpack {}, value {};", x, packed, unpacked,
                                      s.get(out));
            }
        };
        packOne(s.min, 0);
        packOne(s.max, 0);
        packOne(s.max + 0.6f * s.factor, 1);           // rounds to one step past the end
        packOne(s.min - 0.6f * s.factor, 1);
        packOne(s.min - 0.4f * s.factor, 0);           // rounds back onto the first valid step
        for (float bad : {kNaN, kInf, -kInf, 1e30f, -1e30f}) {
            packOne(bad, 1);                           // 1e30 would overflow a naive lroundf()
        }
        check(ok, std::format("{}.{} limits and invalid input", f.name, s.name),
              ok ? std::format("[{}, {}] valid; one step out, NaN, +-inf, +-1e30 -> invalid", s.min,
                               s.max)
                 : detail);
    }
}

// Every signal of the frame invalid at once: each one is counted.
template <typename Msg> void allInvalidAreCounted(const Frame<Msg>& f)
{
    Msg in{};
    for (const auto& s : f.signals) {
        s.set(in, kNaN);
    }
    std::uint8_t d[8];
    Msg out{};
    const int packed   = f.pack(d, &in);
    const int unpacked = f.unpack(&out, d, f.dlc);
    const auto n       = static_cast<int>(f.signals.size());
    check(packed == n && unpacked == n, std::format("{}: all signals invalid -> {}", f.name, n),
          std::format("pack {}, unpack {}, bytes [{}]", packed, unpacked, hex(d, f.dlc)));
}

template <typename Msg> void framing(const Frame<Msg>& f)
{
    const Msg in = midMessage(f);

    // Unused bytes are written as 0, whatever was in the buffer before.
    std::uint8_t d[8];
    std::memset(d, 0xAA, sizeof d);
    f.pack(d, &in);
    bool zeros = true;
    for (int i = f.dlc; i < 8; ++i) {
        zeros = zeros && d[i] == 0;
    }

    // Bytes past the frame length don't matter to unpack.
    std::uint8_t noisy[8];
    std::memcpy(noisy, d, sizeof d);
    for (int i = f.dlc; i < 8; ++i) {
        noisy[i] = 0x5A;
    }
    Msg clean{}, dirty{};
    f.unpack(&clean, d, f.dlc);
    f.unpack(&dirty, noisy, 8);
    bool same = true;
    for (const auto& s : f.signals) {
        same = same && s.get(clean) == s.get(dirty);
    }

    // A frame shorter than the agreed length is refused.
    Msg untouched{};
    const int shortResult = f.unpack(&untouched, d, static_cast<std::uint8_t>(f.dlc - 1));

    check(zeros && same && shortResult == -1,
          std::format("{}: unused bytes 0, extra bytes ignored, short frame -> -1", f.name),
          std::format("bytes [{}], extra bytes changed nothing: {}, {}-byte frame -> {}", hex(d, 8),
                      same, f.dlc - 1, shortResult));
}

// Raw values that aren't the marker but still lie outside the range (only
// possible for throttle/brake: 0..200 valid, 255 marker, 201..254 neither).
void outOfRangeRawDecodesInvalid()
{
    const std::uint8_t d[8] = {201, 254, 0, 0, 0, 0, 0, 0};
    car_can_drive_cmd out{};
    const int invalid = car_can_drive_cmd_unpack(&out, d, 2);
    check(invalid == 2 && std::isnan(out.throttle) && std::isnan(out.brake),
          "DRIVE_CMD raw 201 and 254 (above 100 %) unpack as invalid",
          std::format("result {}, throttle {}, brake {}", invalid, out.throttle, out.brake));
}

// One invalid signal doesn't spoil its neighbour.
void signalsAreIndependent()
{
    car_can_chassis in{.wheel_speed = kNaN, .steer_angle = 0.2f};
    std::uint8_t d[8];
    car_can_chassis out{};
    const int packed   = car_can_chassis_pack(d, &in);
    const int unpacked = car_can_chassis_unpack(&out, d, CAR_CAN_DLC_CHASSIS);
    check(packed == 1 && unpacked == 1 && std::isnan(out.wheel_speed) &&
              std::abs(out.steer_angle - 0.2f) < 1e-4f,
          "an invalid wheel speed leaves the steering angle intact",
          std::format("bytes [{}], wheel {}, steer {:.4f}", hex(d, 4), out.wheel_speed,
                      out.steer_angle));
}

// ---------------------------------------------------------------------------
// car.dbc must describe the same frames and signals as the header.

struct DbcSignal {
    int start = -1, length = -1;
    bool littleEndian = false, isSigned = false;
    double factor = 0, offset = 0;
};
struct DbcFrame {
    unsigned id = 0, dlc = 0;
    std::string sender;
    std::map<std::string, DbcSignal> signals;
};

std::map<std::string, DbcFrame> readDbc(const std::string& path, bool& found)
{
    std::ifstream file(path);
    found = file.good();
    std::map<std::string, DbcFrame> frames;
    // BO_ 512 CHASSIS: 4 SIM
    const std::regex frameLine(R"(^BO_\s+(\d+)\s+(\w+)\s*:\s*(\d+)\s+(\w+))");
    //  SG_ wheel_speed : 0|16@1+ (0.01,0) [0|655.34] "m/s" ECU
    const std::regex signalLine(
        R"(^\s+SG_\s+(\w+)\s*:\s*(\d+)\|(\d+)@([01])([+-])\s*\(\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*\))");
    std::string line, current;
    std::smatch m;
    while (std::getline(file, line)) {
        if (std::regex_search(line, m, frameLine)) {
            current         = m[2];
            frames[current] = {.id      = static_cast<unsigned>(std::stoul(m[1])),
                               .dlc     = static_cast<unsigned>(std::stoul(m[3])),
                               .sender  = m[4],
                               .signals = {}};
        } else if (!current.empty() && std::regex_search(line, m, signalLine)) {
            frames[current].signals[m[1]] = {.start        = std::stoi(m[2]),
                                             .length       = std::stoi(m[3]),
                                             .littleEndian = m[4] == "1",
                                             .isSigned     = m[5] == "-",
                                             .factor       = std::stod(m[6]),
                                             .offset       = std::stod(m[7])};
        }
    }
    return frames;
}

void dbcMatchesTheHeader()
{
    bool found     = false;
    const auto dbc = readDbc(CAR_CAN_DBC_PATH, found);
    check(found, "common/can/car.dbc exists", CAR_CAN_DBC_PATH);
    if (!found) {
        return;
    }

    struct Expected {
        const char* frame;
        unsigned id, dlc;
        const char* sender;
        const char* signal;
        int start, length;
        bool isSigned;
        double factor;
    };
    const Expected rows[] = {
        {"STEER_CMD", CAR_CAN_ID_STEER_CMD, CAR_CAN_DLC_STEER_CMD, "ECU", "steer_angle", 0, 16,
         true, 0.0001},
        {"DRIVE_CMD", CAR_CAN_ID_DRIVE_CMD, CAR_CAN_DLC_DRIVE_CMD, "ECU", "throttle", 0, 8, false,
         0.005},
        {"DRIVE_CMD", CAR_CAN_ID_DRIVE_CMD, CAR_CAN_DLC_DRIVE_CMD, "ECU", "brake", 8, 8, false,
         0.005},
        {"CHASSIS", CAR_CAN_ID_CHASSIS, CAR_CAN_DLC_CHASSIS, "SIM", "wheel_speed", 0, 16, false,
         0.01},
        {"CHASSIS", CAR_CAN_ID_CHASSIS, CAR_CAN_DLC_CHASSIS, "SIM", "steer_angle", 16, 16, true,
         0.0001},
        {"LANE", CAR_CAN_ID_LANE, CAR_CAN_DLC_LANE, "SIM", "lateral_offset", 0, 16, true, 0.001},
        {"LANE", CAR_CAN_ID_LANE, CAR_CAN_DLC_LANE, "SIM", "heading_error", 16, 16, true, 0.0001},
        {"LANE", CAR_CAN_ID_LANE, CAR_CAN_DLC_LANE, "SIM", "curvature", 32, 16, true, 0.00001},
        {"LAP", CAR_CAN_ID_LAP, CAR_CAN_DLC_LAP, "SIM", "distance", 0, 16, false, 0.1},
        {"CRUISE_SET", CAR_CAN_ID_CRUISE_SET, CAR_CAN_DLC_CRUISE_SET, "HMI", "set_speed", 0, 16,
         false, 0.01},
    };
    for (const Expected& e : rows) {
        const auto f = dbc.find(e.frame);
        if (f == dbc.end()) {
            check(false, std::format("car.dbc: {}.{}", e.frame, e.signal), "frame not found");
            continue;
        }
        const auto s = f->second.signals.find(e.signal);
        if (s == f->second.signals.end()) {
            check(false, std::format("car.dbc: {}.{}", e.frame, e.signal), "signal not found");
            continue;
        }
        const DbcFrame& df  = f->second;
        const DbcSignal& ds = s->second;
        check(df.id == e.id && df.dlc == e.dlc && df.sender == e.sender && ds.start == e.start &&
                  ds.length == e.length && ds.littleEndian && ds.isSigned == e.isSigned &&
                  std::abs(ds.factor - e.factor) < 1e-12 && ds.offset == 0.0,
              std::format("car.dbc: {}.{}", e.frame, e.signal),
              std::format("id {} len {} from {}, {}|{}@{}{} ({},{})", df.id, df.dlc, df.sender,
                          ds.start, ds.length, ds.littleEndian ? 1 : 0, ds.isSigned ? '-' : '+',
                          ds.factor, ds.offset));
    }
}

template <typename Msg> void frameChecks(const Frame<Msg>& f)
{
    roundTrips(f);
    limits(f);
    allInvalidAreCounted(f);
    framing(f);
}

} // namespace

int main()
{
    idsLengthsAndPeriods();
    exactBytes();
    frameChecks(kSteerCmd);
    frameChecks(kDriveCmd);
    frameChecks(kChassis);
    frameChecks(kLane);
    frameChecks(kLap);
    frameChecks(kCruiseSet);
    outOfRangeRawDecodesInvalid();
    signalsAreIndependent();
    dbcMatchesTheHeader();
    return test::report();
}
