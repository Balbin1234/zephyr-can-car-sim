cmake_minimum_required(VERSION 3.25)

project(car_sim
    VERSION 0.1.0
    DESCRIPTION "Top-down car simulator controlled over SocketCAN"
    LANGUAGES C CXX
)

# Write build/compile_commands.json so editors (C/C++ extension, clangd)
# see the exact flags and include paths the compiler uses.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(FetchContent)

# --- SDL3: window, OpenGL context, input (later: gamepad, audio) -----------
# Static library only, no tests/examples. Wayland is off because WSLg runs
# X11 apps through XWayland just fine, and it saves us the Wayland dev packages.
set(SDL_SHARED        OFF)
set(SDL_STATIC        ON)
set(SDL_TEST_LIBRARY  OFF)
set(SDL_TESTS         OFF)
set(SDL_EXAMPLES      OFF)
set(SDL_INSTALL       OFF)
set(SDL_WAYLAND       OFF)
# Two optional X11 extensions we don't need; each would need one more -dev package.
set(SDL_X11_XSCRNSAVER OFF)   # inhibit screensaver   (libxss-dev)
set(SDL_X11_XTEST      OFF)   # synthesize input      (libxtst-dev)

FetchContent_Declare(SDL3
    GIT_REPOSITORY https://github.com/libsdl-org/SDL.git
    GIT_TAG        release-3.4.20
    GIT_SHALLOW    TRUE
    SYSTEM          # treat SDL's headers as system headers: no warnings from them
)

# --- glad 2: OpenGL function loader, generated at configure time -----------
# glad's CMake helper lives in its cmake/ subfolder, hence SOURCE_SUBDIR.
# Generating needs Python 3 with jinja2 (apt: python3-jinja2).
FetchContent_Declare(glad
    GIT_REPOSITORY https://github.com/Dav1dde/glad.git
    GIT_TAG        v2.0.8
    GIT_SHALLOW    TRUE
    SOURCE_SUBDIR  cmake
)

FetchContent_MakeAvailable(SDL3 glad)

# REPRODUCIBLE: use the OpenGL spec bundled with this glad release instead of
# downloading the newest one from Khronos, so every build generates the same code.
glad_add_library(glad_gl_core_45 REPRODUCIBLE API gl:core=4.5)

# --- The simulator executable ----------------------------------------------
add_executable(car_sim
    src/main.cpp
)

target_compile_features(car_sim PRIVATE cxx_std_20)
set_target_properties(car_sim PROPERTIES CXX_EXTENSIONS OFF)   # -std=c++20, not gnu++20

# Warnings for our own code only; SDL and glad are separate targets.
target_compile_options(car_sim PRIVATE -Wall -Wextra -Wpedantic)

target_link_libraries(car_sim PRIVATE SDL3::SDL3 glad_gl_core_45)
