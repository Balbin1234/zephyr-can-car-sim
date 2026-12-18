# The steering ECU: lane keeping. Follows the right lane using LANE
# (offset, heading error, curvature) and sends STEER_CMD.
#
# Build from the repo root with scripts/ecu-build.sh steering, or by hand:
#   west build -b native_sim ecus/steering -d build/steering
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(steering LANGUAGES C)

# Only this ECU's own code. The CAN message set and the shared ECU
# helpers come from the repo's Zephyr module, switched on in prj.conf.
target_sources(app PRIVATE src/main.c src/pd.c)
