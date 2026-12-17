# sim

The host-side car simulator: C++20, SDL3 for window and input, OpenGL 4.5
core for rendering. It is the "physical car": it runs the vehicle physics,
publishes the sensor frames on `vcan0` and applies the commands the ECUs
send back (see [common/can](../common/can/README.md) for the frames).

Dependencies (SDL3, glad, GLM, Dear ImGui) are fetched and built by CMake
via `FetchContent`, so nothing third-party is vendored into the repository.

From the repo root:

```sh
scripts/run.sh               # build (Debug) if needed, then run
scripts/run.sh -- --can      # start with the CAN bus driving (C toggles)
scripts/run.sh -- --can --no-hmi   # same, but don't send CRUISE_SET (for scripts/step-test.sh)
scripts/run.sh --release     # same with an optimised build
scripts/build.sh --clean     # wipe build/sim and rebuild from scratch
scripts/test.sh              # build and run all tests
```

The scripts are thin wrappers around plain CMake, which works just as well:

```sh
cmake -S sim -B build/sim -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build/sim -j
./build/sim/car_sim
```

## Layout

| Folder          | Library    | Contents                                                     |
|-----------------|------------|--------------------------------------------------------------|
| `src/core/`     | `sim_core` | Physics, track, the command fail-safe. No SDL, GL or OS calls |
| `src/can/`      | `sim_can`  | `CanSocket` (one raw socket), `CanLink` (I/O thread, fixed send rates), `VehicleBus` (the message set on top), `CarNode` (physics on the bus's 10 ms tick) |
| `src/platform/` | `car_sim`  | SDL window and keyboard                                      |
| `src/render/`   | `car_sim`  | OpenGL: shader, camera, car and track                        |
| `src/ui/`       | `car_sim`  | The ImGui HUD                                                |
| `src/app/`      | `car_sim`  | The main loop that ties it together                          |
| `tests/`        |            | One executable per area, run by CTest                        |

Physics runs on the CAN thread, every 10 ms: read the commands, step, send
the sensors (`src/can/car_node.hpp`). The main thread only reads the keyboard
and draws. All timing uses `CLOCK_MONOTONIC` (`steady_clock`), never SDL's
timer, which counts on a different clock.

`can_link`, `vehicle_bus` and `car_node` need `vcan0` (`scripts/vcan-up.sh`)
and report "Skipped" without it. Don't run them while the sim is running: they use
the same bus.

## Cruise-control HMI

The sim also plays the driver's cruise-control buttons: `+`/`-` change the
set speed in 5 km/h steps (`0` resets it), and it goes out as `CRUISE_SET`
(0x300) every 100 ms from start-up. With `--no-hmi` the sim stays silent and
shows the set speed another node sends instead (the step test).

The plot in the bottom-right corner shows the last 20 s of set speed, speed,
throttle and brake (`src/ui/response_history.hpp`, drawn in `src/ui/hud.cpp`).
