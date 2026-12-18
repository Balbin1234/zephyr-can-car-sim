# car_can: the CAN message set (IDs, byte layout, scaling, pack/unpack),
# shared by the simulator and the ECUs. Plain C11, no OS calls.
#
# This file is the simulator's build of it (add_subdirectory). The ECUs get
# car_can.c through the repo's Zephyr module instead: zephyr/CMakeLists.txt,
# switched on with CONFIG_CAR_CAN.
add_library(car_can STATIC car_can.c)
target_include_directories(car_can PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})   # #include "car_can.h"
target_compile_features(car_can PUBLIC c_std_11)
set_target_properties(car_can PROPERTIES C_EXTENSIONS OFF)   # -std=c11, not gnu11

# The sim's warning set (sim/CMakeLists.txt: project_warnings, -Werror
# included), plus: byte packing is where silent truncation bites, so make
# every narrowing conversion an explicit cast.
target_link_libraries(car_can PRIVATE project_warnings)
target_compile_options(car_can PRIVATE -Wconversion -Wsign-conversion)

# lroundf() and friends live in libm on Linux.
find_library(MATH_LIBRARY m)
if(MATH_LIBRARY)
    target_link_libraries(car_can PUBLIC ${MATH_LIBRARY})
endif()
