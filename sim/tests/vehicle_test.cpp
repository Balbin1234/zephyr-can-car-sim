// Checks for the kinematic bicycle model (stepVehicle in core/vehicle.cpp).
//
// Links only sim_core: no window, no SDL, no GL. Runs thousands of steps in
// milliseconds, which is exactly why Simulation never reads a clock.
//
// Run:  scripts/test.sh      (or: ctest --test-dir build/sim --output-on-failure)

#include "core/vehicle.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <iostream>
#include <numbers>
#include <string>

namespace {

constexpr double kDt = 0.01; // same physics step as the app

int failures = 0;

void check(bool ok, const std::string& name, const std::string& detail)
{
    std::cout << (ok ? "[PASS] " : "[FAIL] ") << name << ": " << detail << '\n';
    if (!ok) {
        ++failures;
    }
}

bool near(double actual, double expected, double tolerance)
{
    return std::abs(actual - expected) <= tolerance;
}

// Runs the model for `seconds` with a fixed command. `onStep` sees every
// intermediate state, for checks like "speed never goes negative".
template <typename OnStep>
VehicleState simulate(VehicleState state, const VehicleCommand& command,
                      const VehicleParams& params, double seconds, OnStep onStep)
{
    const auto steps = static_cast<int>(std::lround(seconds / kDt));
    for (int i = 0; i < steps; ++i) {
        state = stepVehicle(state, command, params, kDt);
        onStep(state);
    }
    return state;
}

VehicleState simulate(const VehicleState& state, const VehicleCommand& command,
                      const VehicleParams& params, double seconds)
{
    return simulate(state, command, params, seconds, [](const VehicleState&) {});
}

void standsStill()
{
    const VehicleState s = simulate({}, {}, {}, 10.0);
    const bool ok =
        s.x == 0.0 && s.y == 0.0 && s.heading == 0.0 && s.speed == 0.0 && s.steerAngle == 0.0;
    check(ok, "no input, no motion",
          std::format("after 10 s: x={} y={} heading={} speed={} steer={}", s.x, s.y, s.heading,
                      s.speed, s.steerAngle));
}

void accelerates()
{
    const VehicleParams p{};
    const VehicleState s  = simulate({}, {.throttle = 1.0}, p, 1.0);
    const double expected = p.maxAccel - p.rollingDecel; // drag is negligible from standstill
    check(near(s.speed, expected, 0.05), "full throttle for 1 s",
          std::format("speed {:.3f} m/s, expected ~{:.3f}", s.speed, expected));
    check(s.x > 1.5 && s.x < 1.8 && s.y == 0.0 && s.heading == 0.0, "drives straight along +x",
          std::format("x={:.3f} m (expected ~1.7), y={}, heading={}", s.x, s.y, s.heading));
}

void topSpeed()
{
    const VehicleParams p{};
    const VehicleState s = simulate({}, {.throttle = 1.0}, p, 120.0);
    // Drive force and resistance balance: maxAccel = rollingDecel + dragCoeff * v^2.
    const double expected = std::sqrt((p.maxAccel - p.rollingDecel) / p.dragCoeff);
    check(near(s.speed, expected, 0.5), "top speed",
          std::format("{:.2f} m/s ({:.0f} km/h), expected {:.2f} m/s", s.speed, s.speed * 3.6,
                      expected));
}

void brakesToStandstill()
{
    double minSpeed = 1e9;
    const VehicleState start{.speed = 20.0};
    const VehicleState s = simulate(start, {.brake = 1.0}, {}, 5.0, [&](const VehicleState& st) {
        minSpeed = std::min(minSpeed, st.speed);
    });
    check(s.speed == 0.0 && minSpeed >= 0.0, "full brake from 20 m/s stops, never reverses",
          std::format("speed after 5 s: {}, lowest speed seen: {}", s.speed, minSpeed));

    const VehicleState coasted = simulate({.speed = 5.0}, {}, {}, 60.0);
    check(coasted.speed == 0.0, "coasting stops at exactly 0",
          std::format("speed after 60 s with no input: {}", coasted.speed));
}

void steeringIsRateLimited()
{
    const VehicleParams p{};
    const VehicleCommand fullLeft{.steerAngle = p.maxSteerAngle};

    const VehicleState after100ms = simulate({}, fullLeft, p, 0.1);
    const double expected         = p.maxSteerRate * 0.1;
    check(near(after100ms.steerAngle, expected, 1e-9), "steering moves at maxSteerRate",
          std::format("after 0.1 s: {:.4f} rad, expected {:.4f}", after100ms.steerAngle, expected));

    const VehicleState after1s = simulate({}, fullLeft, p, 1.0);
    check(
        near(after1s.steerAngle, p.maxSteerAngle, 1e-9), "steering stops at the request",
        std::format("after 1 s: {:.4f} rad, expected {:.4f}", after1s.steerAngle, p.maxSteerAngle));

    const VehicleState overRequest = simulate({}, {.steerAngle = 2.0}, p, 2.0);
    check(near(overRequest.steerAngle, p.maxSteerAngle, 1e-9), "steering is clamped to full lock",
          std::format("asked for 2.0 rad, got {:.4f}", overRequest.steerAngle));
}

void fullLockDrivesACircle()
{
    // No resistance, so speed stays constant without throttle.
    VehicleParams p{};
    p.rollingDecel = 0.0;
    p.dragCoeff    = 0.0;

    const double v      = 5.0;
    const double delta  = p.maxSteerAngle;
    const double radius = p.wheelbase / std::tan(delta); // turning radius of the rear axle
    const double lap    = 2.0 * std::numbers::pi * radius / v;

    double minX = 0, maxX = 0, minY = 0, maxY = 0;
    const VehicleState start{.speed = v, .steerAngle = delta};
    const VehicleState s =
        simulate(start, {.steerAngle = delta}, p, 3.0 * lap, [&](const VehicleState& st) {
            minX = std::min(minX, st.x);
            maxX = std::max(maxX, st.x);
            minY = std::min(minY, st.y);
            maxY = std::max(maxY, st.y);
        });

    const double measured = 0.25 * ((maxX - minX) + (maxY - minY));
    check(near(measured, radius, 0.05), "full lock drives a circle of radius L / tan(delta)",
          std::format("radius {:.3f} m, expected {:.3f} m", measured, radius));
    check(minY > -0.01 && maxY > 2.0 * radius - 0.1, "positive steering turns left",
          std::format("circle spans y = {:.2f} .. {:.2f} (left of the start)", minY, maxY));
    check(near(s.heading, 3.0 * 2.0 * std::numbers::pi, 0.1), "heading is not wrapped",
          std::format("after 3 laps: {:.3f} rad, expected ~{:.3f} (3 x 2 pi)", s.heading,
                      6.0 * std::numbers::pi));
}

void isDeterministic()
{
    const VehicleCommand c{.throttle = 0.7, .steerAngle = 0.3};
    const VehicleState a = simulate({}, c, {}, 30.0);
    const VehicleState b = simulate({}, c, {}, 30.0);
    check(a.x == b.x && a.y == b.y && a.heading == b.heading && a.speed == b.speed,
          "same inputs, same result", std::format("x {} vs {}", a.x, b.x));
}

} // namespace

int main()
{
    standsStill();
    accelerates();
    topSpeed();
    brakesToStandstill();
    steeringIsRateLimited();
    fullLockDrivesACircle();
    isDeterministic();

    std::cout << (failures == 0 ? "\nAll checks passed\n"
                                : std::format("\n{} check(s) failed\n", failures));
    return failures == 0 ? 0 : 1;
}
