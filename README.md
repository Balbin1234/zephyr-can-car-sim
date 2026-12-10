# zephyr-can-car-sim

A top-down car simulator (C++20, OpenGL) whose car is controlled by
**Zephyr RTOS ECUs** talking over a **virtual CAN bus**, all running on
Linux/WSL2.

<!-- TODO: add a GIF or screenshot here as soon as there is something to see.
     It is the first thing a visitor looks at. -->

<!-- TODO (milestone M6): CI badge -->

## Why

Modern cars are distributed systems: dozens of ECUs exchanging messages on
CAN under real-time constraints. This project rebuilds a small version of
that end to end — vehicle physics, a bus, and firmware on a real RTOS — to
practise embedded C, modern C++, and systems integration.

## Architecture

```
┌───────────────────────────┐
│ sim/  C++20 · SDL3 · GL   │   the "physical car":
│ physics · rendering · I/O │   publishes sensors, applies actuator commands
└─────────────┬─────────────┘
              │ SocketCAN
═════════╤════╧════════════════╤═════════════════════╤═══════  vcan0
         │                     │                     │
┌────────┴─────────┐  ┌────────┴─────────┐  ┌────────┴─────────┐
│ ecus/powertrain  │  │ ecus/brake       │  │ ecus/body        │
│ Zephyr native_sim│  │ Zephyr native_sim│  │ Zephyr native_sim│
└──────────────────┘  └──────────────────┘  └──────────────────┘

common/can: message IDs and payload layouts, shared by all of the above
```

The simulator plays the role of "the physical car": it publishes sensor
values on the bus and applies actuator commands it receives. All control
logic lives in the ECUs. *(ECU names are provisional.)*

## Repository layout

| Path        | Contents                                                        |
|-------------|-----------------------------------------------------------------|
| `sim/`      | Host simulator: C++20, SDL3, OpenGL 4.5                          |
| `ecus/`     | One Zephyr application per ECU                                   |
| `common/`   | C headers shared by sim and ECUs (CAN protocol)                  |
| `scripts/`  | Dev and CI helpers (formatting, vcan setup, ...)                 |
| `docs/`     | Design notes and the [development log](docs/devlog.md)           |

## Getting started

Tested on Ubuntu 24.04 under WSL2 (WSLg for the window).

```sh
# Prerequisites (TODO: complete with the SDL3 X11 dev packages you installed)
sudo apt install build-essential cmake git python3-jinja2 clang-format

# Build and run the simulator (Debug by default; add --release for an optimised build)
scripts/run.sh

# Or step by step
scripts/build.sh            # configures on first run, then builds into build/sim
./build/sim/car_sim
```

From PowerShell on Windows: `wsl -d ubuntu-24.04 --cd ~/dev/zephyr-can-car-sim scripts/run.sh`

ECU build instructions will follow with milestone M4.

## Roadmap

- [x] **M0 – Foundations**: repo layout, formatting, conventions
- [x] **M1 – Window**: SDL3 + OpenGL 4.5 core context in WSLg
- [x] **M2 – Car on screen**: a top-down car driven with the keyboard around a closed track
  - [x] Structure: `sim_core` physics library, RAII `Window`, fixed-timestep loop at 100 Hz
  - [x] Draw the car on a ground grid (shader, vertex buffer, 2D camera that follows the car)
  - [x] Kinematic bicycle model + keyboard input; interpolated rendering
  - [x] Closed track with a centre line
  - [x] HUD with speed and steering angle
- [ ] **M3 – Virtual bus**: `vcan0` setup script, SocketCAN in the sim, shared message definitions in `common/`
- [ ] **M4 – First ECU**: Zephyr app on `native_sim` that reads sensor frames and sends actuator commands
- [ ] **M5 – More ECUs**: e.g. brake/ABS, body/lights; heartbeats and timeout handling
- [ ] **M6 – CI**: GitHub Actions builds sim + ECUs, format check, Twister tests
- [ ] **M7 – Polish**: HUD with bus traffic, logging/replay with `candump`, demo video

The current milestone is broken into tasks; later ones get theirs when work
starts. Week-by-week progress is in the [devlog](docs/devlog.md).

## Contributing / conventions

See [CONTRIBUTING.md](CONTRIBUTING.md) for commit messages, branches and
planning.

## License

[MIT](LICENSE)
