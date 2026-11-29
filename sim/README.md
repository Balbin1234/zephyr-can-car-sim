# sim

The host-side car simulator: C++20, SDL3 for window and input, OpenGL 4.5
core for rendering. Later it will own the vehicle physics and talk to the
ECUs over SocketCAN (`vcan0`).

Dependencies (SDL3, glad) are fetched and built by CMake via `FetchContent`,
so nothing third-party is vendored into the repository.

```sh
cmake -S sim -B build/sim
cmake --build build/sim -j
./build/sim/car_sim
```
