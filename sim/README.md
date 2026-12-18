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
scripts/run.sh -- --headless # no window: the car on the bus only (for scripts/lap-check.sh, CI)
scripts/run.sh -- --screenshot 20  # save a PNG of the window after 20 s (F10: any time) to build/screenshots/
scripts/run.sh -- --can --cruise 50  # start with the set speed at 50 km/h instead of 0
scripts/run.sh -- --record 8,12      # save 15 frames/s from 8 s to 20 s to build/record/, then quit
                                     # (scripts/record-gif.sh makes the README's GIF this way)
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
| `src/core/`     | `sim_core` | Physics, track, the command fail-safe, lap and lane scoring. No SDL, GL or OS calls |
| `src/can/`      | `sim_can`  | `CanSocket` (one raw socket), `CanLink` (I/O thread, fixed send rates), `VehicleBus` (the message set on top), `CarNode` (physics on the bus's 10 ms tick) |
| `src/platform/` | `car_sim`  | SDL window and keyboard                                      |
| `src/render/`   | `car_sim`  | OpenGL: shader, camera, car and track                        |
| `src/ui/`       | `car_sim`  | The ImGui HUD                                                |
| `src/app/`      | `car_sim`  | The main loop that ties it together; `--headless` without it |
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

## Lane keeping

`LANE` carries the quantities a lane camera reports, but ideal: the offset
from the road's centre line, the heading error and the road's curvature
(`Track::curvatureAt()`: the heading's change per metre over a 2 m window),
exact and at the car, with no look-ahead, noise or delay. A realistic lane
sensor model is a later step.

The HUD scores lane keeping against the centre of the right-hand lane
(`src/core/lap_tracker.hpp`): the lane error now, the lap count and time, and
the worst and rms lane error of each lap, measured from the start line. The
plot above the speed plot shows the last 20 s of lane error, with the red
lines where a wheel touches a lane line (±0.85 m), and the steering:
requested, actual, the heading error, and "road", atan(wheelbase ×
curvature), the angle that follows the curve exactly.

## Headless

`car_sim --headless` runs only the car's CAN node: no window, no SDL, CAN
mode, and no HMI (`CRUISE_SET` must come from another node). It prints a
status line every second and one per finished lap, and stops on Ctrl+C or
SIGTERM. `scripts/lap-check.sh` uses it, and CI will (M6).

`--lane-fault <at>,<for>` (headless or windowed) blinds the lane camera: from
`<at>` seconds of simulated time, for `<for>` seconds, LANE keeps its rate
but every signal carries the invalid marker. It tests the steering ECU's
fail-safe, e.g. `scripts/up.sh --headless -- --lane-fault 15.5,2`.
