# sim

The host-side car simulator: C++20, SDL3 for window and input, OpenGL 4.5
core for rendering. Later it will own the vehicle physics and talk to the
ECUs over SocketCAN (`vcan0`).

Dependencies (SDL3, glad) are fetched and built by CMake via `FetchContent`,
so nothing third-party is vendored into the repository.

From the repo root:

```sh
scripts/run.sh               # build (Debug) if needed, then run
scripts/run.sh --release     # same with an optimised build
scripts/build.sh --clean     # wipe build/sim and rebuild from scratch
```

The scripts are thin wrappers around plain CMake, which works just as well:

```sh
cmake -S sim -B build/sim -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build/sim -j
./build/sim/car_sim
```
