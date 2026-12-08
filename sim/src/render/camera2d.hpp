#pragma once

#include <glm/mat4x4.hpp>
#include <glm/vec2.hpp>

// Top-down orthographic camera, north-up: world +x points right and +y up on
// screen, exactly like GL clip space, so nothing needs flipping.
//
// Zoom is a fixed number of framebuffer pixels per metre. Resizing the window
// therefore shows more or less of the world but never stretches it: a 4.2 m
// car is always 4.2 * pixelsPerMeter pixels long.
struct Camera2D {
    glm::dvec2 center{0.0, 0.0};   // [m] world point at the middle of the screen
    double pixelsPerMeter = 20.0;  // [px/m]
    glm::ivec2 viewportSize{1, 1}; // [px] framebuffer size

    // [m] distance from the centre to the right and top edges of the screen.
    glm::dvec2 halfExtent() const;

    // World metres -> GL clip space.
    glm::mat4 viewProjection() const;
};
