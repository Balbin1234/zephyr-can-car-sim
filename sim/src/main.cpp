#include <SDL3/SDL_main.h> // no-op on Linux; keeps main() portable to Windows/macOS

#include "app/app.hpp"

#include <cstdlib>
#include <exception>
#include <iostream>
#include <string_view>

// Usage: car_sim [--can]
//   --can   start with the CAN bus driving instead of the keyboard (C toggles)
int main(int argc, char* argv[])
{
    bool startInCanMode = false;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        if (arg == "--can") {
            startInCanMode = true;
        } else {
            std::cerr << "usage: car_sim [--can]\n";
            return EXIT_FAILURE;
        }
    }

    try {
        App app(startInCanMode);
        app.run();
    } catch (const std::exception& e) {
        std::cerr << "Fatal: " << e.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
