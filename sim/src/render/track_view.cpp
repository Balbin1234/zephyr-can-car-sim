#include "render/track_view.hpp"

#include <glm/vec4.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

namespace {

constexpr glm::vec4 kAsphaltColor{0.27f, 0.28f, 0.30f, 1.0f};
constexpr glm::vec4 kPaintColor{0.93f, 0.93f, 0.90f, 1.0f}; // road markings

constexpr double kStep = 0.5; // [m] length of each piece of a band along the track

// Road markings [m], roughly as on a Swedish two-lane road.
constexpr double kLineWidth  = 0.15;
constexpr double kEdgeInset  = 0.25; // edge line centre, inside the asphalt edge
constexpr double kDashLength = 3.0;
constexpr double kDashGap    = 9.0;
constexpr double kStartTile  = 0.5; // chequered start line: squares this size, two rows

// Appends triangles covering the band between two lateral offsets from the
// centre line (+ left), from distance `from` to `to` along the track.
void appendBand(std::vector<glm::vec2>& out, const Track& track, double offsetA, double offsetB,
                double from, double to)
{
    const int pieces = std::max(1, static_cast<int>(std::ceil((to - from) / kStep)));

    auto edgePoint = [&](double distance, double offset) {
        const double heading = track.headingAt(distance);
        const glm::dvec2 left{-std::sin(heading), std::cos(heading)};
        return glm::vec2{track.pointAt(distance) + offset * left};
    };

    for (int k = 0; k < pieces; ++k) {
        const double s0    = from + (to - from) * k / pieces;
        const double s1    = from + (to - from) * (k + 1) / pieces;
        const glm::vec2 a0 = edgePoint(s0, offsetA);
        const glm::vec2 b0 = edgePoint(s0, offsetB);
        const glm::vec2 a1 = edgePoint(s1, offsetA);
        const glm::vec2 b1 = edgePoint(s1, offsetB);
        out.insert(out.end(), {a0, b0, a1, a1, b0, b1}); // two triangles per piece
    }
}

Mesh makeRoad(const Track& track)
{
    std::vector<glm::vec2> triangles;
    const double half = 0.5 * track.width();
    appendBand(triangles, track, half, -half, 0.0, track.length());
    return Renderer::createMesh(triangles);
}

Mesh makeEdgeLines(const Track& track)
{
    std::vector<glm::vec2> triangles;
    const double centre = 0.5 * track.width() - kEdgeInset;
    for (const double side : {+1.0, -1.0}) {
        appendBand(triangles, track, side * (centre - 0.5 * kLineWidth),
                   side * (centre + 0.5 * kLineWidth), 0.0, track.length());
    }
    return Renderer::createMesh(triangles);
}

Mesh makeCentreLine(const Track& track)
{
    std::vector<glm::vec2> triangles;
    // Whole dash periods only, so the pattern doesn't bunch up where the lap closes.
    const auto periods  = static_cast<int>(track.length() / (kDashLength + kDashGap));
    const double period = track.length() / periods;
    for (int k = 0; k < periods; ++k) {
        // Start half a gap in, so the start line sits between two dashes.
        const double start = k * period + 0.5 * kDashGap;
        appendBand(triangles, track, 0.5 * kLineWidth, -0.5 * kLineWidth, start,
                   start + kDashLength);
    }
    return Renderer::createMesh(triangles);
}

Mesh makeStartLine(const Track& track)
{
    std::vector<glm::vec2> triangles;
    const double half  = 0.5 * track.width();
    const auto columns = static_cast<int>(std::round(track.width() / kStartTile));
    const double tile  = track.width() / columns;
    for (int row = 0; row < 2; ++row) {
        for (int column = 0; column < columns; ++column) {
            if ((row + column) % 2 == 0) { // every other square is painted
                const double right = -half + column * tile;
                appendBand(triangles, track, right + tile, right, row * kStartTile,
                           (row + 1) * kStartTile);
            }
        }
    }
    return Renderer::createMesh(triangles);
}

} // namespace

TrackView::TrackView(const Track& track)
    : road_(makeRoad(track)), edgeLines_(makeEdgeLines(track)), centreLine_(makeCentreLine(track)),
      startLine_(makeStartLine(track))
{
}

void TrackView::draw(Renderer& renderer) const
{
    renderer.drawMesh(road_, kAsphaltColor); // asphalt first, markings on top
    renderer.drawMesh(edgeLines_, kPaintColor);
    renderer.drawMesh(centreLine_, kPaintColor);
    renderer.drawMesh(startLine_, kPaintColor);
}
