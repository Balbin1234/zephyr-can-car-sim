# The car_sim module's build (zephyr/module.yml): Zephyr runs this for every
# ECU, after the ECU's prj.conf has been merged into its Kconfig, so the
# CONFIG_* switches from zephyr/Kconfig are known here.
#
# zephyr_library_named() makes a static library that Zephyr links into the
# app with the kernel's compiler flags, C library and include paths, which a
# plain add_library() would not get.

set(CAR_SIM_COMMON ${ZEPHYR_CURRENT_MODULE_DIR}/common)

if(CONFIG_CAR_CAN)
    zephyr_library_named(car_can)
    zephyr_library_sources(${CAR_SIM_COMMON}/can/car_can.c)
    # The same strict conversion warnings as the sim's build of it: byte
    # packing is where silent truncation bites.
    zephyr_library_compile_options(-Wconversion -Wsign-conversion)
    # zephyr_include_directories, not the library's own: the app needs
    # #include "car_can.h" too.
    zephyr_include_directories(${CAR_SIM_COMMON}/can)
endif()

if(CONFIG_CAR_ECU)
    add_subdirectory(${CAR_SIM_COMMON}/ecu ${CMAKE_CURRENT_BINARY_DIR}/car_ecu)
endif()
