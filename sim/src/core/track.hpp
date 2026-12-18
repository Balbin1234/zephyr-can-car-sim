#pragma once

#include <glm/vec2.hpp>

#include <span>
#include <vector>

// Where a point is relative to the track.
struct TrackPosition {
    double distance      = 0.0; // [m] along the centre line from the start, in [0, length)
    double lateralOffset = 0.0; // [m] from the centre line: + left, - right (ISO 8855)
    double heading       = 0.0; // [rad] direction of the centre line there, in [-pi, pi]
    double curvature     = 0.0; // [1/m] of the centre line there: 1/radius, + bends left
};

// A closed road, described by its centre line and its width.
//
// The centre line is a smooth closed curve (a centripetal Catmull-Rom spline)
// through a few hand-placed control points, stored as a polyline with points
// about `spacing` metres apart. Everything else (drawing the road, where the
// car is, later the lane-keeping ECU's "sensor") is derived from that polyline.
//
// Distances are measured along the centre line from the first control point,
// in the driving direction, and wrap around at length().
//
// Part of sim_core: no SDL or OpenGL includes here (the build enforces it).
class Track {
public:
    // `controlPoints` in driving order, at least 3, no two neighbours equal.
    // Throws std::invalid_argument otherwise, or if width or spacing <= 0.
    Track(std::span<const glm::dvec2> controlPoints, double width, double spacing = 0.5);

    const std::vector<glm::dvec2>& centreLine() const; // closed: the last point joins the first
    double width() const;                               // [m] edge to edge
    double length() const;                              // [m] one lap along the centre line

    // The centre line at `distance` metres from the start (any value; it wraps).
    glm::dvec2 pointAt(double distance) const;
    double headingAt(double distance) const; // [rad], smooth between polyline points
    // [1/m] 1/radius of the centre line, + = bends left (counter-clockwise),
    // averaged over about 2 m so the polyline's corners don't show up as spikes.
    double curvatureAt(double distance) const;

    // The closest point on the centre line to `point`, as a TrackPosition.
    // Checks every segment: fine for a few thousand points at 100 Hz.
    TrackPosition locate(glm::dvec2 point) const;

private:
    struct Segment {
        std::size_t index; // segment from points_[index] to the next point
        double fraction;   // [0..1] position along it
    };
    Segment segmentAt(double distance) const;
    double wrapDistance(double distance) const; // into [0, length)

    std::vector<glm::dvec2> points_;
    std::vector<double> distances_; // [m] at each point; one extra entry = length
    std::vector<double> headings_;  // [rad] tangent direction at each point
    std::vector<double> curvatures_; // [1/m] at each point
    double width_ = 0.0;
};

// How far a heading points away from the road direction: carHeading -
// roadHeading, wrapped into [-pi, pi]. Positive = pointing left of the road
// (counter-clockwise, ISO 8855). Together with the lateral offset, this is
// what a lane-keeping controller steers on.
double headingError(double carHeading, double roadHeading);

// The circuit the simulator drives on: about 440 m of two-lane road (2 x 3.5 m),
// counter-clockwise, with a long start straight along +x, a tight left-hander,
// an S-bend and a long sweeper. Tightest corner radius about 12 m.
Track makeDefaultTrack();
