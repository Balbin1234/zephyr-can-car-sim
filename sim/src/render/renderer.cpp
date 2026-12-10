#include "render/renderer.hpp"

#include "render/shader.hpp"

#include <glm/ext/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>

namespace {

// Anti-aliasing samples per pixel; 0 = off. Off because GL runs on the CPU
// here (llvmpipe under WSLg): 4x raised CPU use from ~16% to ~60% of a core
// at 60 fps. On a real GPU, set 4 for smooth edges at almost no cost.
constexpr int kMsaaSamples = 0;

// Uniform locations, fixed in the shader source with layout(location = N)
// (GL 4.3+), so there is no glGetUniformLocation lookup.
constexpr GLint kMvpLocation   = 0;
constexpr GLint kColorLocation = 1;

// Vertex attribute 0 = vec2 position; one vertex buffer binding point.
constexpr GLuint kPositionAttrib = 0;
constexpr GLuint kBindingIndex   = 0;

constexpr const char* kVertexShader = R"glsl(
#version 450 core
layout(location = 0) in vec2 aPosition;
layout(location = 0) uniform mat4 uMvp;
void main()
{
    gl_Position = uMvp * vec4(aPosition, 0.0, 1.0);
}
)glsl";

constexpr const char* kFragmentShader = R"glsl(
#version 450 core
layout(location = 1) uniform vec4 uColor;
out vec4 fragColor;
void main()
{
    fragColor = uColor;
}
)glsl";

constexpr glm::vec4 kBackground{0.25f, 0.42f, 0.21f, 1.0f}; // grass
constexpr glm::vec4 kGridMinor{0.23f, 0.39f, 0.19f, 1.0f};  // every 1 m
constexpr glm::vec4 kGridMajor{0.20f, 0.35f, 0.17f, 1.0f};  // every 10 m

// Below this zoom the 1 m lines would be a solid smear, so they are skipped.
constexpr double kMinPixelsPerMinorLine = 4.0;

// A vertex array with one vec2 attribute read from `buffer`.
GlVertexArray makeVec2VertexArray(const GlBuffer& buffer)
{
    GLuint id = 0;
    glCreateVertexArrays(1, &id);
    GlVertexArray vao{id};
    glVertexArrayVertexBuffer(vao.get(), kBindingIndex, buffer.get(), 0, sizeof(glm::vec2));
    glEnableVertexArrayAttrib(vao.get(), kPositionAttrib);
    glVertexArrayAttribFormat(vao.get(), kPositionAttrib, 2, GL_FLOAT, GL_FALSE, 0);
    glVertexArrayAttribBinding(vao.get(), kPositionAttrib, kBindingIndex);
    return vao;
}

GlBuffer makeBuffer()
{
    GLuint id = 0;
    glCreateBuffers(1, &id);
    return GlBuffer{id};
}

GlFramebuffer makeFramebuffer()
{
    GLuint id = 0;
    glCreateFramebuffers(1, &id);
    return GlFramebuffer{id};
}

GlRenderbuffer makeRenderbuffer()
{
    GLuint id = 0;
    glCreateRenderbuffers(1, &id);
    return GlRenderbuffer{id};
}

} // namespace

Renderer::Renderer()
    : program_(compileProgram(kVertexShader, kFragmentShader)), quadBuffer_(makeBuffer()),
      quadVao_(makeVec2VertexArray(quadBuffer_)), lineBuffer_(makeBuffer()),
      lineVao_(makeVec2VertexArray(lineBuffer_)), msaaFramebuffer_(makeFramebuffer())
{
    // Unit square centred on the origin, as a 4-vertex triangle strip.
    constexpr std::array<glm::vec2, 4> kQuad{
        {{-0.5f, -0.5f}, {0.5f, -0.5f}, {-0.5f, 0.5f}, {0.5f, 0.5f}}};
    // Immutable storage: uploaded once, never changed.
    glNamedBufferStorage(quadBuffer_.get(), sizeof(kQuad), kQuad.data(), 0);

    GLint maxSamples = 0;
    glGetIntegerv(GL_MAX_SAMPLES, &maxSamples);
    msaaSamples_ = std::min(kMsaaSamples, static_cast<int>(maxSamples));
    if (msaaSamples_ > 0) {
        std::cout << "anti-aliasing: " << msaaSamples_ << "x MSAA\n";
    } else {
        std::cout << "anti-aliasing: off\n";
    }
}

void Renderer::resize(glm::ivec2 framebufferSize)
{
    size_ = framebufferSize;
    glViewport(0, 0, size_.x, size_.y);
    if (msaaSamples_ == 0 || size_.x <= 0 || size_.y <= 0) {
        return; // no MSAA, or minimised: nothing to allocate
    }

    // New multisampled colour buffer at the new size. Attach it before the
    // old one is released (when msaaColor_ is reassigned).
    GlRenderbuffer color = makeRenderbuffer();
    glNamedRenderbufferStorageMultisample(color.get(), msaaSamples_, GL_RGBA8, size_.x, size_.y);
    glNamedFramebufferRenderbuffer(msaaFramebuffer_.get(), GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER,
                                   color.get());
    msaaColor_ = std::move(color);

    if (glCheckNamedFramebufferStatus(msaaFramebuffer_.get(), GL_FRAMEBUFFER) !=
        GL_FRAMEBUFFER_COMPLETE) {
        std::cerr << "MSAA framebuffer incomplete; continuing without anti-aliasing\n";
        msaaSamples_ = 0;
    }
}

bool Renderer::usingMsaa() const
{
    return msaaSamples_ > 0 && size_.x > 0 && size_.y > 0;
}

void Renderer::beginFrame(const Camera2D& camera)
{
    camera_         = camera;
    viewProjection_ = camera.viewProjection();

    // 0 = the window's own framebuffer.
    glBindFramebuffer(GL_FRAMEBUFFER, usingMsaa() ? msaaFramebuffer_.get() : 0);
    glClearColor(kBackground.r, kBackground.g, kBackground.b, kBackground.a);
    glClear(GL_COLOR_BUFFER_BIT);
    glUseProgram(program_.get());
}

void Renderer::endFrame()
{
    if (!usingMsaa()) {
        return;
    }
    // Blitting a multisampled buffer into a single-sampled one averages each
    // pixel's samples: that "resolve" is where the smooth edges come from.
    glBlitNamedFramebuffer(msaaFramebuffer_.get(), 0, 0, 0, size_.x, size_.y, 0, 0, size_.x,
                           size_.y, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void Renderer::drawGrid()
{
    const glm::dvec2 half = camera_.halfExtent();
    const glm::dvec2 min  = camera_.center - half;
    const glm::dvec2 max  = camera_.center + half;

    std::vector<glm::vec2> minor;
    std::vector<glm::vec2> major;
    const bool drawMinor = camera_.pixelsPerMeter >= kMinPixelsPerMinorLine;

    // A line at whole metre `i`: every 10th metre is a major line.
    auto addLine = [&](long i, glm::dvec2 from, glm::dvec2 to) {
        if (i % 10 == 0) {
            major.emplace_back(from);
            major.emplace_back(to);
        } else if (drawMinor) {
            minor.emplace_back(from);
            minor.emplace_back(to);
        }
    };

    // Vertical lines at every whole metre across the visible area, then horizontal ones.
    for (auto x = std::lround(std::floor(min.x)); x <= std::lround(std::ceil(max.x)); ++x) {
        const auto xm = static_cast<double>(x);
        addLine(x, {xm, min.y}, {xm, max.y});
    }
    for (auto y = std::lround(std::floor(min.y)); y <= std::lround(std::ceil(max.y)); ++y) {
        const auto ym = static_cast<double>(y);
        addLine(y, {min.x, ym}, {max.x, ym});
    }

    drawLines(minor, kGridMinor); // minor first, so major lines win where they cross
    drawLines(major, kGridMajor);
}

void Renderer::drawRect(glm::vec2 center, glm::vec2 size, float angle, const glm::vec4& color)
{
    // Model matrix, applied right to left: scale the unit square to size,
    // rotate it, then move it to its centre.
    glm::mat4 model = glm::translate(glm::mat4{1.0f}, glm::vec3{center, 0.0f});
    model           = glm::rotate(model, angle, glm::vec3{0.0f, 0.0f, 1.0f});
    model           = glm::scale(model, glm::vec3{size, 1.0f});

    const glm::mat4 mvp = viewProjection_ * model;
    glProgramUniformMatrix4fv(program_.get(), kMvpLocation, 1, GL_FALSE, glm::value_ptr(mvp));
    glProgramUniform4fv(program_.get(), kColorLocation, 1, glm::value_ptr(color));

    glBindVertexArray(quadVao_.get());
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
}

Mesh Renderer::createMesh(std::span<const glm::vec2> triangles)
{
    Mesh mesh{.buffer = makeBuffer(), .vertexArray = {}, .vertexCount = 0};
    if (!triangles.empty()) {
        // Immutable storage, like the unit quad: uploaded once, never changed.
        glNamedBufferStorage(mesh.buffer.get(), static_cast<GLsizeiptr>(triangles.size_bytes()),
                             triangles.data(), 0);
    }
    mesh.vertexArray = makeVec2VertexArray(mesh.buffer);
    mesh.vertexCount = static_cast<GLsizei>(triangles.size());
    return mesh;
}

void Renderer::drawMesh(const Mesh& mesh, const glm::vec4& color)
{
    if (mesh.vertexCount == 0) {
        return;
    }
    glProgramUniformMatrix4fv(program_.get(), kMvpLocation, 1, GL_FALSE,
                              glm::value_ptr(viewProjection_));
    glProgramUniform4fv(program_.get(), kColorLocation, 1, glm::value_ptr(color));

    glBindVertexArray(mesh.vertexArray.get());
    glDrawArrays(GL_TRIANGLES, 0, mesh.vertexCount);
}

void Renderer::drawLines(const std::vector<glm::vec2>& vertices, const glm::vec4& color)
{
    if (vertices.empty()) {
        return;
    }
    // Re-specifying the whole buffer each frame lets the driver hand us fresh
    // memory instead of waiting for the GPU to finish with last frame's data.
    glNamedBufferData(lineBuffer_.get(),
                      static_cast<GLsizeiptr>(vertices.size() * sizeof(glm::vec2)), vertices.data(),
                      GL_STREAM_DRAW);

    glProgramUniformMatrix4fv(program_.get(), kMvpLocation, 1, GL_FALSE,
                              glm::value_ptr(viewProjection_));
    glProgramUniform4fv(program_.get(), kColorLocation, 1, glm::value_ptr(color));

    glBindVertexArray(lineVao_.get());
    glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(vertices.size()));
}
