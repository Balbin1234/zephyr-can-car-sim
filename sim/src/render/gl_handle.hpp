#pragma once

#include <glad/gl.h>

#include <utility>

// RAII wrapper for an OpenGL object name (a GLuint), the GL counterpart of the
// unique_ptr + deleter pattern in platform/Window.
//
// Move-only: a moved-from handle holds 0 and deletes nothing. The Deleter is a
// tiny struct that knows which glDelete* call frees this kind of object.
// Destroy every handle before the GL context goes away (in App, the Window
// member is declared first, so it is destroyed last).
template <typename Deleter> class GlHandle {
public:
    GlHandle() = default;
    explicit GlHandle(GLuint id) : id_(id) {}
    ~GlHandle() { reset(); }

    GlHandle(const GlHandle&)            = delete;
    GlHandle& operator=(const GlHandle&) = delete;

    GlHandle(GlHandle&& other) noexcept : id_(std::exchange(other.id_, 0)) {}
    GlHandle& operator=(GlHandle&& other) noexcept
    {
        if (this != &other) {
            reset();
            id_ = std::exchange(other.id_, 0);
        }
        return *this;
    }

    GLuint get() const { return id_; }

private:
    void reset()
    {
        if (id_ != 0) {
            Deleter{}(id_);
            id_ = 0;
        }
    }

    GLuint id_ = 0;
};

struct GlBufferDeleter {
    void operator()(GLuint id) const { glDeleteBuffers(1, &id); }
};
struct GlVertexArrayDeleter {
    void operator()(GLuint id) const { glDeleteVertexArrays(1, &id); }
};
struct GlShaderDeleter {
    void operator()(GLuint id) const { glDeleteShader(id); }
};
struct GlProgramDeleter {
    void operator()(GLuint id) const { glDeleteProgram(id); }
};
struct GlFramebufferDeleter {
    void operator()(GLuint id) const { glDeleteFramebuffers(1, &id); }
};
struct GlRenderbufferDeleter {
    void operator()(GLuint id) const { glDeleteRenderbuffers(1, &id); }
};

using GlBuffer       = GlHandle<GlBufferDeleter>;
using GlVertexArray  = GlHandle<GlVertexArrayDeleter>;
using GlShader       = GlHandle<GlShaderDeleter>;
using GlProgram      = GlHandle<GlProgramDeleter>;
using GlFramebuffer  = GlHandle<GlFramebufferDeleter>;
using GlRenderbuffer = GlHandle<GlRenderbufferDeleter>;
