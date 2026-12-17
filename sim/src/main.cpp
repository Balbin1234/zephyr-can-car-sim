#include <SDL3/SDL_main.h> // no-op on Linux; keeps main() portable to Windows/macOS

#include "app/app.hpp"

#include <cstdlib>
#include <exception>
#include <iostream>
#include <string_view>

// Usage: car_sim [--can] [--no-hmi]
//   --can      start with the CAN bus driving instead of the keyboard (C toggles)
//   --no-hmi   don't send CRUISE_SET: another node (e.g. scripts/step-test.sh)
//              plays the driver's cruise-control buttons
int main(int argc, char* argv[])
{
    App::Options options;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        if (arg == "--can") {
            options.startInCanMode = true;
        } else if (arg == "--no-hmi") {
            options.hmi = false;
        } else {
            std::cerr << "usage: car_sim [--can] [--no-hmi]\n";
            return EXIT_FAILURE;
        }
    }

    try {
        App app(options);
        app.run();
    } catch (const std::exception& e) {
        std::cerr << "Fatal: " << e.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
