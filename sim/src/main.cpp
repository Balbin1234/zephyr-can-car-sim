#include <SDL3/SDL_main.h> // no-op on Linux; keeps main() portable to Windows/macOS

#include "app/app.hpp"

#include <cstdlib>
#include <exception>
#include <iostream>

int main(int /*argc*/, char* /*argv*/[])
{
    try {
        App app;
        app.run();
    } catch (const std::exception& e) {
        std::cerr << "Fatal: " << e.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
