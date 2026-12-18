# The car_sim module's build (zephyr/module.yml): Zephyr runs this for every
# ECU, after the ECU's prj.conf has been merged into its Kconfig, so the
# CONFIG_* switches from zephyr/Kconfig are known here.
#
# zephyr_library_named() makes a static library that Zephyr links into the
# app with the kernel's compiler flags, C library and include paths, which a
# plain add_library() would not get.

set(CAR_SIM_COMMON ${ZEPHYR_CURRENT_MODULE_DIR}/common)

# --- car_sim_warnings: the sim's warning set, for our own C ------------------
# Linked by car_can and car_ecu below and by each ECU's `app`, never by
# Zephyr's own libraries: the kernel and drivers keep Zephyr's flags.
#
# Zephyr's include folders come in with -I, so its headers would be checked
# as if they were ours. Repeating them with -isystem marks them as system
# headers for our targets only (gcc: -isystem wins over -I for the same
# folder), so warnings from inside them, and from its macros, are skipped.
# The options come after Zephyr's in the compile line, so ours win where
# they disagree (Zephyr turns -Wunused-but-set-variable off).
add_library(car_sim_warnings INTERFACE)
target_compile_options(car_sim_warnings INTERFACE
    -Wall -Wextra -Wpedantic
    $<$<BOOL:${CONFIG_CAR_SIM_WARNINGS_AS_ERRORS}>:-Werror>
)
target_include_directories(car_sim_warnings SYSTEM INTERFACE
    # All of them except common/, which is ours. Not "except this repo":
    # build/ sits in the repo, and its generated headers aren't ours.
    $<FILTER:$<TARGET_PROPERTY:zephyr_interface,INTERFACE_INCLUDE_DIRECTORIES>,EXCLUDE,^${CAR_SIM_COMMON}/>
)

if(CONFIG_CAR_CAN)
    zephyr_library_named(car_can)
    zephyr_library_sources(${CAR_SIM_COMMON}/can/car_can.c)
    # Plus the conversion warnings, as in the sim's build of it: byte
    # packing is where silent truncation bites.
    target_link_libraries(car_can PRIVATE car_sim_warnings)
    zephyr_library_compile_options(-Wconversion -Wsign-conversion)
    # zephyr_include_directories, not the library's own: the app needs
    # #include "car_can.h" too.
    zephyr_include_directories(${CAR_SIM_COMMON}/can)
endif()

if(CONFIG_CAR_ECU)
    add_subdirectory(${CAR_SIM_COMMON}/ecu ${CMAKE_CURRENT_BINARY_DIR}/car_ecu)
endif()
