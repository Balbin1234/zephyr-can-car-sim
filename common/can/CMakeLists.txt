# car_can: the CAN message set (IDs, byte layout, scaling, pack/unpack),
# shared by the simulator and the ECUs. Plain C11, no OS calls.
#
# The simulator pulls this in with add_subdirectory(); the Zephyr apps
# (M4) will do the same or list car_can.c in their own sources.
add_library(car_can STATIC car_can.c)
target_include_directories(car_can PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})   # #include "car_can.h"
target_compile_features(car_can PUBLIC c_std_11)
set_target_properties(car_can PROPERTIES C_EXTENSIONS OFF)   # -std=c11, not gnu11

# Byte packing is where silent truncation bites: make every narrowing
# conversion an explicit cast.
target_compile_options(car_can PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion)

# lroundf() and friends live in libm on Linux.
find_library(MATH_LIBRARY m)
if(MATH_LIBRARY)
    target_link_libraries(car_can PUBLIC ${MATH_LIBRARY})
endif()
