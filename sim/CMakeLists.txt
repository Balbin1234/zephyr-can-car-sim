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

# --- GLM: vector/matrix maths, shared by physics and rendering ---------------
# Header-only: GLM 1.0 would otherwise compile itself into a library by default.
# GLM's CMakeLists predates policy CMP0077, so its option() would ignore a plain
# set() from us; turning the policy on makes our value win.
set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)
set(GLM_BUILD_LIBRARY OFF)

FetchContent_Declare(glm
    GIT_REPOSITORY https://github.com/g-truc/glm.git
    GIT_TAG        1.0.1
    GIT_SHALLOW    TRUE
    SYSTEM
)

# --- Dear ImGui: the HUD (later also debug panels) ---------------------------
# ImGui ships no CMake build, so FetchContent only downloads it and the
# imgui target below compiles the few files we need.
FetchContent_Declare(imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG        v1.93.1
    GIT_SHALLOW    TRUE
)

FetchContent_MakeAvailable(SDL3 glad glm imgui)

# REPRODUCIBLE: use the OpenGL spec bundled with this glad release instead of
# downloading the newest one from Khronos, so every build generates the same code.
glad_add_library(glad_gl_core_45 REPRODUCIBLE API gl:core=4.5)

# The ImGui core plus two backends: SDL3 (window events, display size) and
# OpenGL 3 (drawing; it loads the GL functions it needs by itself).
add_library(imgui STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_sdl3.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
)
target_include_directories(imgui SYSTEM PUBLIC    # SYSTEM: no warnings from ImGui's headers
    ${imgui_SOURCE_DIR}
    ${imgui_SOURCE_DIR}/backends
)
target_link_libraries(imgui PUBLIC SDL3::SDL3)

# --- Shared settings for our own targets -----------------------------------
# Warnings for our own code only; third-party targets never link this, and
# their headers come in as SYSTEM includes, so they can't trip it either.
# The ECUs use the same set (zephyr/CMakeLists.txt).
#
# -Werror because a warning nobody has to fix gets ignored. The switch is for
# a newer compiler that adds warnings before the code is fixed (cached: it
# stays OFF in that build folder until set back to ON):
#   cmake -B build/sim -DCAR_SIM_WARNINGS_AS_ERRORS=OFF
option(CAR_SIM_WARNINGS_AS_ERRORS "Treat warnings in our own code as errors" ON)
add_library(project_warnings INTERFACE)
target_compile_options(project_warnings INTERFACE
    -Wall -Wextra -Wpedantic
    $<$<BOOL:${CAR_SIM_WARNINGS_AS_ERRORS}>:-Werror>
)

# --- sim_core: vehicle physics and simulation state -------------------------
# Pure C++ + GLM. It deliberately does NOT link SDL or glad, so any SDL/GL
# include in src/core/ fails to compile. That keeps the physics free of
# windowing and rendering, testable on its own, and drivable from CAN later.
add_library(sim_core STATIC
    src/core/vehicle.cpp
    src/core/simulation.cpp
    src/core/track.cpp
    src/core/command_guard.cpp
    src/core/lap_tracker.cpp
)

target_include_directories(sim_core PUBLIC src)   # #include "core/vehicle.hpp"
target_compile_features(sim_core PUBLIC cxx_std_20)
set_target_properties(sim_core PROPERTIES CXX_EXTENSIONS OFF)   # -std=c++20, not gnu++20
target_link_libraries(sim_core
    PUBLIC  glm::glm
    PRIVATE project_warnings
)

# --- car_can: the CAN message set, shared with the ECUs ----------------------
# Lives outside sim/ because the Zephyr apps build it too; its own
# CMakeLists.txt sets the C standard and warnings.
set(CAR_CAN_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../common/can)
add_subdirectory(${CAR_CAN_DIR} ${CMAKE_CURRENT_BINARY_DIR}/common_can)

# --- sim_can: the simulator's node on the CAN bus ---------------------------
# Linux only (SocketCAN, timerfd, poll) and kept out of sim_core, which stays
# portable and free of OS calls. CanSocket and CanLink move raw frames;
# VehicleBus gives them meaning with common/can; CarNode runs the physics on
# the bus's 10 ms tick.
add_library(sim_can STATIC
    src/can/can_socket.cpp
    src/can/can_link.cpp
    src/can/vehicle_bus.cpp
    src/can/car_node.cpp
)
target_include_directories(sim_can PUBLIC src)
target_compile_features(sim_can PUBLIC cxx_std_20)
set_target_properties(sim_can PROPERTIES CXX_EXTENSIONS OFF)
find_package(Threads REQUIRED)
target_link_libraries(sim_can
    PUBLIC  Threads::Threads
            sim_core            # BusCommands, for the fail-safe
    PRIVATE car_can
            project_warnings
)

# --- The simulator executable ----------------------------------------------
# Platform (SDL window, input), rendering (GL) and the main loop.
add_executable(car_sim
    src/main.cpp
    src/app/app.cpp
    src/app/headless.cpp
    src/platform/keyboard.cpp
    src/platform/window.cpp
    src/render/camera2d.cpp
    src/render/car_view.cpp
    src/render/renderer.cpp
    src/render/shader.cpp
    src/render/track_view.cpp
    src/ui/hud.cpp
)

# The HUD font, read from ImGui's checkout at startup (falls back to ImGui's
# built-in font if the file is missing).
target_compile_definitions(car_sim PRIVATE
    HUD_FONT_PATH="${imgui_SOURCE_DIR}/misc/fonts/Roboto-Medium.ttf"
)

target_compile_features(car_sim PRIVATE cxx_std_20)
set_target_properties(car_sim PROPERTIES CXX_EXTENSIONS OFF)
target_link_libraries(car_sim PRIVATE
    sim_core
    sim_can
    SDL3::SDL3
    glad_gl_core_45
    imgui
    project_warnings
)

# --- Tests -------------------------------------------------------------------
# Plain executables that link sim_core only (no window, no GL), registered with
# CTest. Run them with scripts/test.sh.
enable_testing()

add_executable(vehicle_test tests/vehicle_test.cpp)
set_target_properties(vehicle_test PROPERTIES CXX_EXTENSIONS OFF)
target_link_libraries(vehicle_test PRIVATE sim_core project_warnings)
add_test(NAME vehicle COMMAND vehicle_test)

add_executable(track_test tests/track_test.cpp)
set_target_properties(track_test PROPERTIES CXX_EXTENSIONS OFF)
target_link_libraries(track_test PRIVATE sim_core project_warnings)
add_test(NAME track COMMAND track_test)

add_executable(command_guard_test tests/command_guard_test.cpp)
set_target_properties(command_guard_test PROPERTIES CXX_EXTENSIONS OFF)
target_link_libraries(command_guard_test PRIVATE sim_core project_warnings)
add_test(NAME command_guard COMMAND command_guard_test)

add_executable(lap_tracker_test tests/lap_tracker_test.cpp)
set_target_properties(lap_tracker_test PROPERTIES CXX_EXTENSIONS OFF)
target_link_libraries(lap_tracker_test PRIVATE sim_core project_warnings)
add_test(NAME lap_tracker COMMAND lap_tracker_test)

# Needs vcan0; exits with 77 (reported as "Skipped") when it isn't there.
add_executable(can_link_test tests/can_link_test.cpp)
set_target_properties(can_link_test PROPERTIES CXX_EXTENSIONS OFF)
target_link_libraries(can_link_test PRIVATE sim_can project_warnings)
add_test(NAME can_link COMMAND can_link_test)
set_tests_properties(can_link PROPERTIES SKIP_RETURN_CODE 77)

# The contract checks for common/can, including its DBC file.
add_executable(car_can_test tests/car_can_test.cpp)
set_target_properties(car_can_test PROPERTIES CXX_EXTENSIONS OFF)
target_compile_features(car_can_test PRIVATE cxx_std_20)
target_compile_definitions(car_can_test PRIVATE CAR_CAN_DBC_PATH="${CAR_CAN_DIR}/car.dbc")
target_link_libraries(car_can_test PRIVATE car_can project_warnings)
add_test(NAME car_can COMMAND car_can_test)

# The sim's CAN node end to end: sensors out, commands in. Needs vcan0 like can_link.
add_executable(vehicle_bus_test tests/vehicle_bus_test.cpp)
set_target_properties(vehicle_bus_test PROPERTIES CXX_EXTENSIONS OFF)
target_link_libraries(vehicle_bus_test PRIVATE sim_can car_can project_warnings)
add_test(NAME vehicle_bus COMMAND vehicle_bus_test)
set_tests_properties(vehicle_bus PROPERTIES SKIP_RETURN_CODE 77)

# The car's 10 ms loop on vcan0: freshness, command latency, catch-up.
add_executable(car_node_test tests/car_node_test.cpp)
set_target_properties(car_node_test PROPERTIES CXX_EXTENSIONS OFF)
target_link_libraries(car_node_test PRIVATE sim_can car_can project_warnings)
add_test(NAME car_node COMMAND car_node_test)
set_tests_properties(car_node PROPERTIES SKIP_RETURN_CODE 77)
