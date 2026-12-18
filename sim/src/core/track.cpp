#include "core/track.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace {

constexpr double kTwoLaneRoadWidth = 7.0; // [m] two 3.5 m lanes

// How finely each spline segment is sampled before resampling by distance.
constexpr int kSamplesPerSegment = 64;

// 0.5 = centripetal Catmull-Rom: unlike the uniform variant, it never forms
// loops or cusps when control points are unevenly spaced.
constexpr double kAlpha = 0.5;

// Curvature is measured over this many points either side (2 x 2 x 0.5 m = 2 m).
constexpr std::size_t kCurvatureHalfWindow = 2;

// Into [-pi, pi].
double wrapAngle(double angle)
{
    return std::remainder(angle, 2.0 * std::numbers::pi);
}

double headingOf(glm::dvec2 direction)
{
    return std::atan2(direction.y, direction.x);
}

// Linear blend of a (at parameter ta) and b (at tb), evaluated at t.
glm::dvec2 blend(glm::dvec2 a, glm::dvec2 b, double ta, double tb, double t)
{
    return ((tb - t) * a + (t - ta) * b) / (tb - ta);
}

// Appends the curve from p1 to p2 (p0 and p3 shape it), excluding p2 itself,
// which starts the next segment. Barry-Goldman form of the Catmull-Rom spline.
void appendSegment(std::vector<glm::dvec2>& out, glm::dvec2 p0, glm::dvec2 p1, glm::dvec2 p2,
                   glm::dvec2 p3)
{
    const double t0 = 0.0;
    const double t1 = t0 + std::pow(glm::distance(p0, p1), kAlpha);
    const double t2 = t1 + std::pow(glm::distance(p1, p2), kAlpha);
    const double t3 = t2 + std::pow(glm::distance(p2, p3), kAlpha);

    for (int k = 0; k < kSamplesPerSegment; ++k) {
        const double t      = t1 + (t2 - t1) * k / kSamplesPerSegment;
        const glm::dvec2 a1 = blend(p0, p1, t0, t1, t);
        const glm::dvec2 a2 = blend(p1, p2, t1, t2, t);
        const glm::dvec2 a3 = blend(p2, p3, t2, t3, t);
        const glm::dvec2 b1 = blend(a1, a2, t0, t2, t);
        const glm::dvec2 b2 = blend(a2, a3, t1, t3, t);
        out.push_back(blend(b1, b2, t1, t2, t));
    }
}

// Points evenly spaced along the closed polyline `dense`, about `spacing` apart.
std::vector<glm::dvec2> resample(const std::vector<glm::dvec2>& dense, double spacing)
{
    const std::size_t n = dense.size();
    std::vector<double> cumulative(n + 1, 0.0);
    for (std::size_t i = 0; i < n; ++i) {
        cumulative[i + 1] = cumulative[i] + glm::distance(dense[i], dense[(i + 1) % n]);
    }
    const double total = cumulative[n];
    const auto count   = static_cast<std::size_t>(std::max(3.0, std::round(total / spacing)));
    const double step  = total / static_cast<double>(count);

    std::vector<glm::dvec2> points;
    points.reserve(count);
    std::size_t j = 0;
    for (std::size_t k = 0; k < count; ++k) {
        const double s = step * static_cast<double>(k);
        while (cumulative[j + 1] < s) {
            ++j;
        }
        const double u = (s - cumulative[j]) / (cumulative[j + 1] - cumulative[j]);
        points.push_back(glm::mix(dense[j], dense[(j + 1) % n], u));
    }
    return points;
}

} // namespace

Track::Track(std::span<const glm::dvec2> controlPoints, double width, double spacing)
    : width_(width)
{
    const std::size_t n = controlPoints.size();
    if (n < 3) {
        throw std::invalid_argument("Track: need at least 3 control points");
    }
    if (width <= 0.0 || spacing <= 0.0) {
        throw std::invalid_argument("Track: width and spacing must be positive");
    }
    for (std::size_t i = 0; i < n; ++i) {
        if (glm::distance(controlPoints[i], controlPoints[(i + 1) % n]) < 1e-6) {
            throw std::invalid_argument("Track: two neighbouring control points are equal");
        }
    }

    // Closed curve: segment i runs from point i to point i+1, shaped by i-1 and i+2.
    std::vector<glm::dvec2> dense;
    dense.reserve(n * kSamplesPerSegment);
    for (std::size_t i = 0; i < n; ++i) {
        appendSegment(dense, controlPoints[(i + n - 1) % n], controlPoints[i],
                      controlPoints[(i + 1) % n], controlPoints[(i + 2) % n]);
    }
    points_ = resample(dense, spacing);

    const std::size_t count = points_.size();
    distances_.assign(count + 1, 0.0);
    headings_.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const glm::dvec2 next = points_[(i + 1) % count];
        const glm::dvec2 prev = points_[(i + count - 1) % count];
        distances_[i + 1]     = distances_[i] + glm::distance(points_[i], next);
        headings_[i]          = headingOf(next - prev); // central difference: smooth
    }

    // Curvature = how fast the heading turns per metre: the heading change
    // across +-kCurvatureHalfWindow points divided by the distance between
    // them. A window of a few points smooths the small kinks the polyline has
    // between neighbours.
    curvatures_.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const std::size_t ahead  = (i + kCurvatureHalfWindow) % count;
        const std::size_t behind = (i + count - kCurvatureHalfWindow) % count;
        const double arc =
            2.0 * static_cast<double>(kCurvatureHalfWindow) * length() / static_cast<double>(count);
        curvatures_[i] = wrapAngle(headings_[ahead] - headings_[behind]) / arc;
    }
}

const std::vector<glm::dvec2>& Track::centreLine() const
{
    return points_;
}

double Track::width() const
{
    return width_;
}

double Track::length() const
{
    return distances_.back();
}

double Track::wrapDistance(double distance) const
{
    const double wrapped = distance - length() * std::floor(distance / length());
    return wrapped < length() ? wrapped : 0.0; // rounding can land exactly on length()
}

Track::Segment Track::segmentAt(double distance) const
{
    const double s = wrapDistance(distance);
    // Last point whose distance is <= s.
    const auto it = std::upper_bound(distances_.begin(), distances_.end(), s);
    const auto i  = static_cast<std::size_t>(std::distance(distances_.begin(), it)) - 1;
    return {i, (s - distances_[i]) / (distances_[i + 1] - distances_[i])};
}

glm::dvec2 Track::pointAt(double distance) const
{
    const auto [i, u] = segmentAt(distance);
    return glm::mix(points_[i], points_[(i + 1) % points_.size()], u);
}

double Track::headingAt(double distance) const
{
    const auto [i, u] = segmentAt(distance);
    const double from = headings_[i];
    const double to   = headings_[(i + 1) % headings_.size()];
    return wrapAngle(from + u * wrapAngle(to - from)); // the short way round
}

double Track::curvatureAt(double distance) const
{
    const auto [i, u] = segmentAt(distance);
    return std::lerp(curvatures_[i], curvatures_[(i + 1) % curvatures_.size()], u);
}

TrackPosition Track::locate(glm::dvec2 point) const
{
    const std::size_t count = points_.size();
    double bestDistanceSq   = INFINITY;
    std::size_t bestIndex   = 0;
    double bestFraction     = 0.0;
    double bestSide         = 0.0;

    for (std::size_t i = 0; i < count; ++i) {
        const glm::dvec2 a  = points_[i];
        const glm::dvec2 ab = points_[(i + 1) % count] - a;
        // Closest point on this segment: project, then keep it within the segment.
        const double u          = std::clamp(glm::dot(point - a, ab) / glm::dot(ab, ab), 0.0, 1.0);
        const glm::dvec2 d      = point - (a + u * ab);
        const double distanceSq = glm::dot(d, d);
        if (distanceSq < bestDistanceSq) {
            bestDistanceSq = distanceSq;
            bestIndex      = i;
            bestFraction   = u;
            bestSide       = ab.x * d.y - ab.y * d.x; // 2D cross product: > 0 means left
        }
    }

    const double distance = wrapDistance(
        distances_[bestIndex] + bestFraction * (distances_[bestIndex + 1] - distances_[bestIndex]));
    return {
        .distance      = distance,
        .lateralOffset = std::copysign(std::sqrt(bestDistanceSq), bestSide),
        .heading       = headingAt(distance),
        .curvature     = curvatureAt(distance),
    };
}

double headingError(double carHeading, double roadHeading)
{
    // std::remainder rounds the quotient to the nearest integer, so the result
    // lands in [-pi, pi] however many turns the unwrapped car heading has made.
    return std::remainder(carHeading - roadHeading, 2.0 * std::numbers::pi);
}

Track makeDefaultTrack()
{
    // [m], counter-clockwise. Tuned by eye and checked by tests/track_test.cpp:
    // tightest radius ~12 m (the left-hander at the top right), and no part of
    // the road comes near another.
    const std::array<glm::dvec2, 13> kControlPoints{{
        {0, 0},    // start/finish, then the long straight
        {70, 0},
        {105, 8},  // fast left-hander
        {120, 35},
        {108, 62}, // tight left-hander
        {80, 68},  // S-bend: a short right, then left again
        {62, 88},
        {30, 100}, // back straight
        {-10, 95},
        {-42, 75}, // long left sweeper
        {-50, 45},
        {-38, 18},
        {-20, 3},
    }};
    return Track(kControlPoints, kTwoLaneRoadWidth);
}
