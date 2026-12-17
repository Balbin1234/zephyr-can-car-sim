# The powertrain ECU: cruise control (a PI speed controller) for the car.
#
# Build from the repo root with scripts/ecu-build.sh powertrain, or by hand:
#   west build -b native_sim ecus/powertrain -d build/powertrain
cmake_minimum_required(VERSION 3.20.0)

# Pulls in Zephyr: the kernel, the board (native_sim), the devicetree and
# Kconfig. It creates the `app` target that our sources go into.
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(powertrain LANGUAGES C)

target_sources(app PRIVATE src/main.c src/pi.c)

# The CAN message set, compiled as part of the app so it gets Zephyr's
# compiler flags and C library (a separate add_library() would not).
set(CAR_CAN_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../common/can)
target_sources(app PRIVATE ${CAR_CAN_DIR}/car_can.c)
target_include_directories(app PRIVATE ${CAR_CAN_DIR})
# The same strict conversion warnings as in the sim's build of it.
set_source_files_properties(${CAR_CAN_DIR}/car_can.c PROPERTIES
    COMPILE_OPTIONS "-Wconversion;-Wsign-conversion"
)
