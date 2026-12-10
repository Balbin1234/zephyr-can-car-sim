#pragma once

#include "core/track.hpp"
#include "render/renderer.hpp"

// How the track looks from above: grey asphalt, solid white edge lines, a
// dashed white centre line between the two lanes, and a chequered start line.
//
// The track never changes, so its triangles are built once here and stay in
// GPU memory; drawing it is four draw calls a frame.
//
// Needs a current GL context: construct it after the Window.
class TrackView {
public:
    explicit TrackView(const Track& track);

    void draw(Renderer& renderer) const;

private:
    Mesh road_;
    Mesh edgeLines_;
    Mesh centreLine_;
    Mesh startLine_;
};
