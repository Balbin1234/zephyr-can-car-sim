// Checks for the track geometry (core/track.cpp) and where the simulation
// puts the car on it (core/simulation.cpp).
//
// Run:  scripts/test.sh      (or: ctest --test-dir build/sim --output-on-failure)

#include "check.hpp"
#include "core/simulation.hpp"
#include "core/track.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace {

using test::check;
using test::near;

constexpr double kPi = std::numbers::pi;

glm::dvec2 leftOf(double heading)
{
    return {-std::sin(heading), std::cos(heading)};
}

// A circle of radius r around the origin, counter-clockwise, from `n` control points.
Track circleTrack(double r, int n = 12)
{
    std::vector<glm::dvec2> points;
    for (int i = 0; i < n; ++i) {
        const double angle = 2.0 * kPi * i / n;
        points.emplace_back(r * std::cos(angle), r * std::sin(angle));
    }
    return Track(points, 7.0);
}

void circleMatchesTheMaths()
{
    const double r     = 50.0;
    const Track circle = circleTrack(r);
    const double exact = 2.0 * kPi * r;
    check(near(circle.length(), exact, 0.005 * exact), "a 12-point circle has length 2 pi r",
          std::format("{:.2f} m, expected {:.2f} m", circle.length(), exact));

    // Counter-clockwise, so the inside of the circle is on the left.
    const TrackPosition inside = circle.locate({r - 5.0, 0.0});
    check(near(inside.lateralOffset, 5.0, 0.05) && near(inside.heading, kPi / 2, 0.01),
          "inside a left-hand circle is +offset",
          std::format("offset {:+.3f} m (expected +5), heading {:.3f} rad (expected {:.3f})",
                      inside.lateralOffset, inside.heading, kPi / 2));
}

void centreLineIsEvenAndClosed()
{
    const Track track  = makeDefaultTrack();
    const auto& points = track.centreLine();
    double shortest    = INFINITY;
    double longest     = 0.0;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const double d = glm::distance(points[i], points[(i + 1) % points.size()]);
        shortest       = std::min(shortest, d);
        longest        = std::max(longest, d);
    }
    // Includes the closing segment from the last point back to the first.
    check(shortest > 0.45 && longest < 0.55, "centre-line points are ~0.5 m apart, lap closed",
          std::format("{} points, segments {:.3f}..{:.3f} m, lap {:.1f} m", points.size(), shortest,
                      longest, track.length()));
}

void locateFindsPointsOnAndBesideTheLine()
{
    const Track track  = makeDefaultTrack();
    double worstOffset = 0.0, worstDistance = 0.0, worstSide = 0.0;
    for (double s = 0.0; s < track.length(); s += 7.3) {
        const glm::dvec2 onLine = track.pointAt(s);
        const TrackPosition on  = track.locate(onLine);
        worstOffset             = std::max(worstOffset, std::abs(on.lateralOffset));
        worstDistance           = std::max(worstDistance, std::abs(on.distance - s));

        const glm::dvec2 side = leftOf(track.headingAt(s));
        const double left     = track.locate(onLine + 2.0 * side).lateralOffset;
        const double right    = track.locate(onLine - 2.0 * side).lateralOffset;
        worstSide             = std::max({worstSide, std::abs(left - 2.0), std::abs(right + 2.0)});
    }
    check(worstOffset < 1e-9 && worstDistance < 1e-6, "points on the centre line: offset 0",
          std::format("worst offset {:.1e} m, worst distance error {:.1e} m", worstOffset,
                      worstDistance));
    check(worstSide < 0.01, "2 m left is +2, 2 m right is -2",
          std::format("worst error {:.4f} m", worstSide));
}

void distanceWrapsAtTheStartLine()
{
    const Track track          = makeDefaultTrack();
    const TrackPosition after  = track.locate(track.pointAt(0.2));
    const TrackPosition before = track.locate(track.pointAt(-0.2));
    check(near(after.distance, 0.2, 1e-6) && near(before.distance, track.length() - 0.2, 1e-6),
          "distance wraps at the start line",
          std::format("0.2 m past: {:.3f} m, 0.2 m before: {:.3f} m (lap {:.3f} m)", after.distance,
                      before.distance, track.length()));
}

void defaultTrackIsDrivable()
{
    const Track track   = makeDefaultTrack();
    const auto& points  = track.centreLine();
    const std::size_t n = points.size();

    // Tightest corner: turning over a 4 m window, radius = arc / angle.
    constexpr std::size_t kWindow = 8; // points, i.e. 4 m
    double tightest               = INFINITY;
    double totalTurn              = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double s    = track.length() * static_cast<double>(i) / static_cast<double>(n);
        const double ds   = track.length() * kWindow / static_cast<double>(n);
        const double turn = std::remainder(track.headingAt(s + ds) - track.headingAt(s), 2.0 * kPi);
        tightest          = std::min(tightest, ds / std::max(std::abs(turn), 1e-12));
        totalTurn +=
            std::remainder(track.headingAt(s + track.length() / n) - track.headingAt(s), 2.0 * kPi);
    }
    check(tightest > 10.0, "tightest corner radius > 10 m",
          std::format("{:.1f} m (full lock turns 4.2 m)", tightest));
    check(near(totalTurn, 2.0 * kPi, 1e-6), "one lap turns exactly once, counter-clockwise",
          std::format("{:.4f} rad, expected {:.4f}", totalTurn, 2.0 * kPi));

    // No two parts of the road (more than 60 m apart along it) come within a road width + 10 m.
    double closest = INFINITY;
    for (std::size_t i = 0; i < n; i += 2) {
        for (std::size_t j = i + 1; j < n; j += 2) {
            const double along = 0.5 * static_cast<double>(std::min(j - i, n - (j - i)));
            if (along > 60.0) {
                closest = std::min(closest, glm::distance(points[i], points[j]));
            }
        }
    }
    check(closest > track.width() + 10.0, "the road never comes near itself",
          std::format("closest approach {:.1f} m", closest));
}

void badInputThrows()
{
    auto throws = [](auto make) {
        try {
            make();
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    const std::vector<glm::dvec2> two{{0, 0}, {10, 0}};
    const std::vector<glm::dvec2> repeated{{0, 0}, {10, 0}, {10, 0}, {0, 10}};
    const std::vector<glm::dvec2> fine{{0, 0}, {10, 0}, {0, 10}};
    check(throws([&] { Track{two, 7.0}; }) && throws([&] { Track{repeated, 7.0}; }) &&
              throws([&] { Track{fine, 0.0}; }) && !throws([&] { Track{fine, 7.0}; }),
          "bad control points or width are rejected",
          "2 points, repeated point and zero width throw; 3 good points don't");
}

void headingErrorWraps()
{
    // Cases: plain difference, the car several turns "unwrapped" (heading is
    // never wrapped in VehicleState), and across the +-pi seam.
    const double small   = headingError(0.30, 0.25);
    const double unwound = headingError(0.30 + 6.0 * kPi, 0.25);
    const double seam    = headingError(kPi - 0.1, -kPi + 0.1); // car 0.2 rad clockwise of road
    const double right   = headingError(-0.2, 0.0);
    check(near(small, 0.05, 1e-12) && near(unwound, 0.05, 1e-9) && near(seam, -0.2, 1e-12) &&
              near(right, -0.2, 1e-12),
          "heading error wraps into [-pi, pi], + = left of the road",
          std::format("{:+.3f}, {:+.3f} (3 turns on), {:+.3f} (across pi), {:+.3f} rad", small,
                      unwound, seam, right));
}

void carStartsInTheRightLane()
{
    const VehicleParams params{};
    Simulation sim(params, makeDefaultTrack());
    const TrackPosition start = sim.trackPosition();
    const double lane         = -0.25 * sim.track().width(); // centre of the right-hand lane
    const double behindLine   = params.wheelbase + 0.5 * (params.length - params.wheelbase) + 1.0;

    check(near(start.lateralOffset, lane, 0.01) &&
              near(start.distance, sim.track().length() - behindLine, 0.01) &&
              near(sim.current().heading, start.heading, 0.01),
          "car starts in the right lane, nose 1 m behind the start line",
          std::format("offset {:+.2f} m (expected {:+.2f}), {:.2f} m behind the line, "
                      "heading error {:.4f} rad",
                      start.lateralOffset, lane, sim.track().length() - start.distance,
                      sim.current().heading - start.heading));

    for (int i = 0; i < 100; ++i) {
        sim.step({.throttle = 1.0}, 0.01);
    }
    const TrackPosition after = sim.trackPosition();
    const double driven = std::remainder(after.distance - start.distance, sim.track().length());
    check(driven > 1.5 && driven < 1.9 && near(after.lateralOffset, lane, 0.1),
          "1 s of throttle moves it ~1.7 m along its lane",
          std::format("{:.2f} m along, offset {:+.2f} m", driven, after.lateralOffset));
}

// LANE sends curvature for the steering ECU's feedforward, so it has to be
// right on a known shape and smooth enough to steer by on the real track.
void curvatureMatchesTheShape()
{
    // 48 control points: a Catmull-Rom spline is only C1, so its curvature
    // steps at every control point; through 12 points that ripple is ~20 %.
    const double r     = 50.0;
    const Track circle = circleTrack(r, 48);
    double worst       = 0.0;
    for (double s = 0.0; s < circle.length(); s += 0.25) {
        worst = std::max(worst, std::abs(circle.curvatureAt(s) - 1.0 / r));
    }
    check(worst < 0.03 / r, "a left-hand circle has curvature +1/r everywhere (within 3 %)",
          std::format("worst {:.6f} 1/m off 1/r = {:.6f}", worst, 1.0 / r));

    const Track track = makeDefaultTrack();
    double integral = 0.0, tightest = 0.0, biggestJump = 0.0;
    double previous        = track.curvatureAt(0.0);
    constexpr double kStep = 0.1;
    for (double s = kStep; s <= track.length() + 1e-9; s += kStep) {
        const double k = track.curvatureAt(s);
        integral += 0.5 * (previous + k) * kStep;
        tightest    = std::max(tightest, std::abs(k));
        biggestJump = std::max(biggestJump, std::abs(k - previous));
        previous    = k;
    }
    check(near(integral, 2.0 * kPi, 0.01), "curvature integrates to one full turn per lap",
          std::format("{:.4f} rad, expected {:.4f}", integral, 2.0 * kPi));
    check(tightest > 1.0 / 13.0 && tightest < 1.0 / 10.0,
          "the tightest corner has a radius of 10 to 13 m",
          std::format("{:.4f} 1/m = radius {:.1f} m", tightest, 1.0 / tightest));
    // The spline's steps at control points stay small: 0.005 1/m is 0.75 deg
    // of feedforward steering with the 2.6 m wheelbase.
    check(biggestJump < 0.005, "curvature changes smoothly (no spikes from the polyline)",
          std::format("largest change over 10 cm: {:.5f} 1/m", biggestJump));

    const TrackPosition onCircle = circle.locate({r + 1.0, 0.0});
    check(near(onCircle.curvature, 1.0 / r, 0.03 / r), "locate() reports the curvature there",
          std::format("{:.6f} 1/m", onCircle.curvature));
}

} // namespace

int main()
{
    circleMatchesTheMaths();
    centreLineIsEvenAndClosed();
    locateFindsPointsOnAndBesideTheLine();
    distanceWrapsAtTheStartLine();
    defaultTrackIsDrivable();
    curvatureMatchesTheShape();
    badInputThrows();
    headingErrorWraps();
    carStartsInTheRightLane();
    return test::report();
}
