#pragma once

#include "render/camera2d.hpp"
#include "render/gl_handle.hpp"

#include <glm/mat4x4.hpp>
#include <glm/vec2.hpp>
#include <glm/vec4.hpp>

#include <span>
#include <vector>

// Triangles uploaded to GPU memory once and drawn every frame (the track).
// Create with Renderer::createMesh.
struct Mesh {
    GlBuffer buffer;
    GlVertexArray vertexArray; // declared after the buffer, so destroyed before it
    GLsizei vertexCount = 0;
};

// Draws flat-coloured shapes in world coordinates (metres).
//
// One shader program does everything: it transforms 2D vertices by a matrix
// and fills them with a single colour. Rectangles reuse one unit-square mesh
// scaled and rotated into place; grid lines go through a small buffer that is
// refilled every frame; static shapes such as the track are Meshes.
//
// Optional anti-aliasing (kMsaaSamples in renderer.cpp, off by default):
// each frame is drawn into an offscreen multisampled framebuffer and resolved
// into the window by endFrame(). That works on any GL 4.5 driver, unlike
// asking the window system for a multisampled window, which llvmpipe under
// WSLg ignores. With it off, drawing goes straight into the window.
//
// Needs a current GL context: construct it after the Window.
class Renderer {
public:
    Renderer();

    // Call once at startup and whenever the framebuffer size changes.
    void resize(glm::ivec2 framebufferSize);

    // Clears the screen and remembers the camera for the draw calls that follow.
    void beginFrame(const Camera2D& camera);

    // Resolves the anti-aliased frame into the window. Call before swapping.
    void endFrame();

    // Ground grid covering the visible area: faint 1 m lines, stronger 10 m lines.
    void drawGrid();

    // A filled rectangle. `angle` [rad] rotates it counter-clockwise about its centre.
    void drawRect(glm::vec2 center, glm::vec2 size, float angle, const glm::vec4& color);

    // Uploads `triangles` (3 vertices each, world coordinates) to GPU memory.
    // Needs a current GL context, like everything here.
    static Mesh createMesh(std::span<const glm::vec2> triangles);
    void drawMesh(const Mesh& mesh, const glm::vec4& color);

private:
    void drawLines(const std::vector<glm::vec2>& vertices, const glm::vec4& color);
    bool usingMsaa() const;

    GlProgram program_;
    GlBuffer quadBuffer_;
    GlVertexArray quadVao_;
    GlBuffer lineBuffer_;
    GlVertexArray lineVao_;

    GlFramebuffer msaaFramebuffer_;
    GlRenderbuffer msaaColor_; // recreated at each resize
    int msaaSamples_ = 0;      // 0 = draw straight into the window
    glm::ivec2 size_{0, 0};    // [px] framebuffer size

    Camera2D camera_{};
    glm::mat4 viewProjection_{1.0f};
};
