# The powertrain ECU: cruise control (a PI speed controller) for the car.
#
# Build from the repo root with scripts/ecu-build.sh powertrain, or by hand:
#   west build -b native_sim ecus/powertrain -d build/powertrain
cmake_minimum_required(VERSION 3.20.0)

# Pulls in Zephyr: the kernel, the board (native_sim), the devicetree and
# Kconfig. It creates the `app` target that our sources go into.
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(powertrain LANGUAGES C)

# Only this ECU's own code. The CAN message set comes from the repo's Zephyr
# module (zephyr/module.yml), switched on with CONFIG_CAR_CAN in prj.conf.
target_sources(app PRIVATE src/main.c src/pi.c)

# The repo's strict warnings (-Wall -Wextra -Wpedantic -Werror) for our
# sources only; Zephyr's code keeps its own flags. Defined by the module.
target_link_libraries(app PRIVATE car_sim_warnings)
