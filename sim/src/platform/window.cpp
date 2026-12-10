// glad must come before anything that could pull in OpenGL headers.
#include <glad/gl.h>

#include "platform/window.hpp"

#include <iostream>
#include <stdexcept>
#include <string>

// Helpers only this file needs. An anonymous namespace makes them invisible to
// other .cpp files (internal linkage), like `static` functions in C.
namespace {

[[noreturn]] void throwSdlError(const char* what)
{
    throw std::runtime_error(std::string{what} + " failed: " + SDL_GetError());
}

const char* glString(GLenum name)
{
    return reinterpret_cast<const char*>(glGetString(name));
}

// OpenGL 4.3+ can report errors as they happen, instead of polling glGetError().
void GLAD_API_PTR glDebugCallback(GLenum /*source*/, GLenum /*type*/, GLuint /*id*/,
                                  GLenum severity, GLsizei /*length*/, const GLchar* message,
                                  const void* /*userParam*/)
{
    if (severity == GL_DEBUG_SEVERITY_NOTIFICATION) {
        return;   // driver chatter, not problems
    }
    std::cerr << "GL: " << message << '\n';
}

} // namespace

// --- SdlGuard ----------------------------------------------------------------
// Nested types are named through the outer class: Window::SdlGuard::...

Window::SdlGuard::SdlGuard()
{
    if (!SDL_Init(SDL_INIT_VIDEO)) {
        throwSdlError("SDL_Init");
    }
}

Window::SdlGuard::~SdlGuard()
{
    SDL_Quit();
}

// --- Deleters ----------------------------------------------------------------

void Window::WindowDeleter::operator()(SDL_Window* window) const noexcept
{
    SDL_DestroyWindow(window);
}

void Window::ContextDeleter::operator()(SDL_GLContext context) const noexcept
{
    SDL_GL_DestroyContext(context);
}

// --- Construction --------------------------------------------------------------
// The return type is written Window::WindowPtr: outside the class body the
// compiler doesn't know yet that we are inside Window when it reads it.

Window::WindowPtr Window::createWindow(const char* title, int width, int height)
{
    // Must be set after SDL_Init and before the window is created.
    // OpenGL 4.5 core profile, with a debug context so the driver reports errors.
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 4);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 5);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, SDL_GL_CONTEXT_DEBUG_FLAG);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);

    WindowPtr window{
        SDL_CreateWindow(title, width, height, SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE)};
    if (!window) {
        throwSdlError("SDL_CreateWindow");
    }
    return window;
}

Window::ContextPtr Window::createContext(SDL_Window* window)
{
    ContextPtr context{SDL_GL_CreateContext(window)};   // also makes it current
    if (!context) {
        throwSdlError("SDL_GL_CreateContext");
    }
    return context;
}

// The init list (after the colon) constructs members; it runs before the body.
// sdl_ is not listed, so it is default-constructed, and as the first declared
// member it is constructed first, before createWindow runs.
Window::Window(const char* title, int width, int height)
    : window_(createWindow(title, width, height)), context_(createContext(window_.get()))
{
    // All three members exist now. If anything below throws, they are still
    // destroyed in reverse order; only ~Window itself doesn't run.

    // Load OpenGL function pointers. Only valid once a context is current.
    if (gladLoadGL(SDL_GL_GetProcAddress) == 0) {
        throw std::runtime_error("Failed to load OpenGL functions");
    }

    // Show which renderer we really got: D3D12 (NVIDIA ...) = GPU, llvmpipe = CPU.
    std::cout << "GL_RENDERER: " << glString(GL_RENDERER) << '\n'
              << "GL_VERSION:  " << glString(GL_VERSION) << std::endl;

    glEnable(GL_DEBUG_OUTPUT);
    glEnable(GL_DEBUG_OUTPUT_SYNCHRONOUS);   // report on the call that caused it
    glDebugMessageCallback(glDebugCallback, nullptr);
}

// --- Member functions ----------------------------------------------------------

SDL_Window* Window::handle() const
{
    return window_.get();   // .get() gives the raw pointer for C APIs
}

SDL_GLContext Window::glContext() const
{
    return context_.get();
}

glm::ivec2 Window::framebufferSize() const
{
    glm::ivec2 size{0, 0};
    SDL_GetWindowSizeInPixels(window_.get(), &size.x, &size.y);
    return size;
}

bool Window::setVsync(bool on)
{
    // vsync: swap() waits for the display's refresh, capping the frame rate
    return SDL_GL_SetSwapInterval(on ? 1 : 0);
}

void Window::swap()
{
    SDL_GL_SwapWindow(window_.get());
}
