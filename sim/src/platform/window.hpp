#pragma once

#include <glm/vec2.hpp>
#include <SDL3/SDL.h>

#include <memory>

// The application window with its OpenGL 4.5 core context.
//
// Owns three resources: the SDL video subsystem, the SDL window and the GL
// context. Each is a member that releases itself (RAII), so there is no
// cleanup code anywhere else: whichever step fails in the constructor, the
// members built so far are destroyed in reverse order, and on normal exit the
// same happens when the Window goes out of scope.
//
// The class declaration lives here, in the header, exactly once. window.cpp
// only *defines* the member functions, using the Window:: prefix.
class Window {
public:   // class members are private unless you say otherwise
    // Creates everything; throws std::runtime_error with SDL's message on failure.
    Window(const char* title, int width, int height);

    // Not copyable. Declaring the copy operations deleted also means the
    // compiler generates no move operations, so Window is not movable either.
    Window(const Window&)            = delete;
    Window& operator=(const Window&) = delete;

    // No destructor is declared: the compiler-generated one destroys the
    // members in reverse order, which is all the cleanup there is.

    // `const` after the parameter list = this function does not modify the Window.
    SDL_Window* handle() const;
    SDL_GLContext glContext() const;
    glm::ivec2 framebufferSize() const;   // in pixels; can differ from the window size
    // Returns false if the driver refuses (e.g. llvmpipe under WSLg has no vsync).
    [[nodiscard]] bool setVsync(bool on);
    void swap();

private:
    // "SDL is initialised" as an object: SDL_Init in the constructor,
    // SDL_Quit in the destructor.
    struct SdlGuard {
        SdlGuard();
        ~SdlGuard();
        SdlGuard(const SdlGuard&)            = delete;
        SdlGuard& operator=(const SdlGuard&) = delete;
    };

    // Deleters: tell unique_ptr which SDL function releases the pointer.
    struct WindowDeleter {
        void operator()(SDL_Window* window) const noexcept;
    };
    struct ContextDeleter {
        void operator()(SDL_GLContext context) const noexcept;
    };

    // SDL_GLContext is itself a pointer (SDL_GLContextState*), so the
    // unique_ptr's element type is the struct it points to.
    using WindowPtr  = std::unique_ptr<SDL_Window, WindowDeleter>;
    using ContextPtr = std::unique_ptr<SDL_GLContextState, ContextDeleter>;

    // An empty deleter costs nothing: the smart pointer is as small as a raw one.
    static_assert(sizeof(WindowPtr) == sizeof(SDL_Window*));

    // Helpers used in the constructor's init list. `static` = no `this`, so
    // they cannot touch members that are not constructed yet.
    static WindowPtr createWindow(const char* title, int width, int height);
    static ContextPtr createContext(SDL_Window* window);

    // ORDER MATTERS. Members are constructed in declaration order (never in
    // init-list order) and destroyed in reverse: context, then window, then
    // SDL_Quit. -Wreorder warns if the init list disagrees with this order.
    SdlGuard sdl_;
    WindowPtr window_;
    ContextPtr context_;
};
