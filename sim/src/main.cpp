#include <glad/gl.h>
#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>   // no-op on Linux; keeps main() portable to Windows/macOS

#include <cstdlib>
#include <iostream>

namespace {

constexpr int kWindowWidth  = 1280;
constexpr int kWindowHeight = 720;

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

int main(int /*argc*/, char* /*argv*/[])
{
    if (!SDL_Init(SDL_INIT_VIDEO)) {
        std::cerr << "SDL_Init failed: " << SDL_GetError() << '\n';
        return EXIT_FAILURE;
    }

    // OpenGL 4.5 core profile, with a debug context so the driver reports errors.
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 4);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 5);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, SDL_GL_CONTEXT_DEBUG_FLAG);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);

    SDL_Window* window = SDL_CreateWindow("Car Sim", kWindowWidth, kWindowHeight,
                                          SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE);
    if (window == nullptr) {
        std::cerr << "SDL_CreateWindow failed: " << SDL_GetError() << '\n';
        SDL_Quit();
        return EXIT_FAILURE;
    }

    SDL_GLContext context = SDL_GL_CreateContext(window);
    if (context == nullptr) {
        std::cerr << "SDL_GL_CreateContext failed: " << SDL_GetError() << '\n';
        SDL_DestroyWindow(window);
        SDL_Quit();
        return EXIT_FAILURE;
    }

    SDL_GL_SetSwapInterval(1);   // vsync: cap the loop at the display's refresh rate

    // Load OpenGL function pointers. Only valid once a context is current.
    if (gladLoadGL(SDL_GL_GetProcAddress) == 0) {
        std::cerr << "Failed to load OpenGL functions\n";
        SDL_GL_DestroyContext(context);
        SDL_DestroyWindow(window);
        SDL_Quit();
        return EXIT_FAILURE;
    }

    // Show which renderer we really got: D3D12 (NVIDIA ...) = GPU, llvmpipe = CPU.
    std::cout << "GL_RENDERER: " << glString(GL_RENDERER) << '\n'
              << "GL_VERSION:  " << glString(GL_VERSION) << std::endl;

    glEnable(GL_DEBUG_OUTPUT);
    glEnable(GL_DEBUG_OUTPUT_SYNCHRONOUS);   // report on the call that caused it
    glDebugMessageCallback(glDebugCallback, nullptr);

    // The framebuffer can differ from the window size (display scaling), so ask for it.
    int fbWidth  = 0;
    int fbHeight = 0;
    SDL_GetWindowSizeInPixels(window, &fbWidth, &fbHeight);
    glViewport(0, 0, fbWidth, fbHeight);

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

        glClearColor(0.12f, 0.14f, 0.17f, 1.0f);   // dark asphalt grey
        glClear(GL_COLOR_BUFFER_BIT);

        SDL_GL_SwapWindow(window);
    }

    SDL_GL_DestroyContext(context);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return EXIT_SUCCESS;
}
