# car_ecu: Zephyr-only helpers shared by the ECUs (car_ecu.h). Built only
# when an ECU sets CONFIG_CAR_ECU=y (see zephyr/Kconfig and
# zephyr/CMakeLists.txt).
#
# Not for the simulator: unlike common/can, this code uses Zephyr APIs.
zephyr_library_named(car_ecu)
zephyr_library_sources(car_ecu.c)
target_link_libraries(car_ecu PRIVATE car_sim_warnings) # zephyr/CMakeLists.txt
zephyr_include_directories(.) # an ECU can #include "car_ecu.h" directly
