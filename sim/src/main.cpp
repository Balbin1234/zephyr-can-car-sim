#include <glad/gl.h>
#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>   // no-op on Linux; keeps main() portable to Windows/macOS

#include "platform/window.hpp"

#include <cstdlib>
#include <exception>
#include <iostream>

namespace {

constexpr int kWindowWidth  = 1280;
constexpr int kWindowHeight = 720;

} // namespace

int main(int /*argc*/, char* /*argv*/[])
{
    try {
        // SDL, window, GL context and GL functions: all or nothing.
        // Everything is released automatically when `window` goes out of scope.
        Window window{"Car Sim", kWindowWidth, kWindowHeight};
        window.setVsync(true);

        // The framebuffer can differ from the window size (display scaling), so ask for it.
        const glm::ivec2 fb = window.framebufferSize();
        glViewport(0, 0, fb.x, fb.y);

        bool running = true;
        while (running) {
            SDL_Event event;
            while (SDL_PollEvent(&event)) {
                switch (event.type) {
                case SDL_EVENT_QUIT:
                    running = false;
                    break;
                case SDL_EVENT_KEY_DOWN:
                    if (event.key.key == SDLK_ESCAPE) {
                        running = false;
                    }
                    break;
                case SDL_EVENT_WINDOW_PIXEL_SIZE_CHANGED:
                    glViewport(0, 0, event.window.data1, event.window.data2);
                    break;
                default:
                    break;
                }
            }

            glClearColor(0.12f, 0.14f, 0.17f, 1.0f); // dark asphalt grey
            glClear(GL_COLOR_BUFFER_BIT);

            window.swap();
        }
    } catch (const std::exception& e) {
        std::cerr << "Fatal: " << e.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
