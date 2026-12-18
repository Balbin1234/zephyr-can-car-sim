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
═════════╤════╧════════════════╤═══════  vcan0
         │                     │
┌────────┴─────────┐  ┌────────┴─────────┐
│ ecus/powertrain  │  │ ecus/steering    │
│ cruise control   │  │ lane keeping     │
│ Zephyr native_sim│  │ Zephyr native_sim│
└──────────────────┘  └──────────────────┘

common/can: message IDs and payload layouts, shared by all of the above
common/ecu: Zephyr helpers shared by the ECUs
```

The simulator plays the role of "the physical car": it publishes sensor
values on the bus and applies actuator commands it receives. All control
logic lives in the ECUs: the powertrain ECU holds the driver's set speed,
the steering ECU keeps the car in the right-hand lane, and each one watches
its inputs and fails safe when they go stale or invalid.

## Repository layout

| Path        | Contents                                                        |
|-------------|-----------------------------------------------------------------|
| `sim/`      | Host simulator: C++20, SDL3, OpenGL 4.5                          |
| `ecus/`     | One Zephyr application per ECU                                   |
| `common/`   | Shared C code: the CAN protocol (sim and ECUs), ECU helpers      |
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

### The CAN bus

```sh
sudo apt install can-utils     # candump, cansend

scripts/vcan-up.sh             # create vcan0 (asks for sudo; again after a WSL restart)
scripts/run.sh -- --can        # start with the bus driving; C switches keyboard/CAN
candump -td vcan0              # watch the sim's frames: 0x200 every 10 ms, ...
```

The sim runs without `vcan0` too: the HUD says so and it keeps retrying.
With nothing sending commands, CAN mode shows **CAN TIMEOUT** and the car
brakes, which is the intended fail-safe. To drive it by hand, play the ECU:

```sh
while true; do cansend vcan0 100#0000; cansend vcan0 101#6400; sleep 0.02; done   # straight, 50 % throttle
```

The frames and signals are listed in [common/can](common/can/README.md).

### The ECUs (Zephyr)

The ECUs are Zephyr apps on `native_sim`: each one is a Linux process that
talks to `vcan0` through Zephyr's own CAN driver. The Zephyr version is
pinned in [`west.yml`](west.yml); the repo's parent folder becomes the west
workspace (`zephyr/`, `modules/`, `.venv/` next to the repo).

```sh
sudo apt install --no-install-recommends gcc-multilib g++-multilib python3-dev python3-venv \
    device-tree-compiler gperf ccache wget xz-utils file make libmagic1
scripts/zephyr-setup.sh             # venv, west, Zephyr v4.5.0, Zephyr SDK (~3 GB, once)

scripts/up.sh                       # vcan0, the car and every ECU in one terminal; Ctrl+C stops all
                                    # (+/- in the window set the cruise speed)
```

One at a time works too: `scripts/run.sh -- --can` for the car, then
`scripts/ecu-run.sh <name>` per ECU in its own terminal.

The HUD plots set speed, speed, throttle and brake, and the lane error and
steering. For numbers, let a test rig play the driver: the step test for the
cruise control ([ecus/powertrain](ecus/powertrain/README.md)) and the lap
check for lane keeping ([ecus/steering](ecus/steering/README.md)).

## Roadmap

- [x] **M0 – Foundations**: repo layout, formatting, conventions
- [x] **M1 – Window**: SDL3 + OpenGL 4.5 core context in WSLg
- [x] **M2 – Car on screen**: a top-down car driven with the keyboard around a closed track
  - [x] Structure: `sim_core` physics library, RAII `Window`, fixed-timestep loop at 100 Hz
  - [x] Draw the car on a ground grid (shader, vertex buffer, 2D camera that follows the car)
  - [x] Kinematic bicycle model + keyboard input; interpolated rendering
  - [x] Closed track with a centre line
  - [x] HUD with speed and steering angle
- [x] **M3 – Virtual bus**: `vcan0` setup script, SocketCAN in the sim, shared message definitions in `common/`
  - [x] `scripts/vcan-up.sh` creates `vcan0`
  - [x] Message set in `common/can`: 5 frames, little-endian, invalid markers, pack/unpack in C11, `car.dbc`
  - [x] SocketCAN in the sim: an I/O thread sends at 100/50/10 Hz from a 10 ms timer (worst jitter 0.14 ms on `vcan0`)
  - [x] Keyboard/CAN switch (C), with a safe stop when commands are missing, stale or invalid
  - [x] HUD: who drives, heading error, bus status, command age, CAN TIMEOUT
  - [x] Tests: message-set contract (49 checks, incl. the DBC), link timing and the sim's bus node on `vcan0`
  - [x] Physics on the bus's 10 ms tick: every CHASSIS frame is a new step, a command applies within one tick
- [x] **M4 – First ECU**: Zephyr app on `native_sim` that reads sensor frames and sends actuator commands
  - [x] West workspace with Zephyr v4.5.0 pinned in `west.yml`, Zephyr SDK 1.0.1, `scripts/zephyr-setup.sh`
  - [x] `ecus/powertrain` skeleton for `native_sim`: CAN on `vcan0` via devicetree overlay, 1 kHz tick, 1 ms real-time sync (receive-to-send 0.9 ms median)
  - [x] `CRUISE_SET` (0x300) in `common/can`; the sim sends it from `+`/`-` (`--no-hmi` to leave it to a test rig)
  - [x] HUD plot of set speed, speed, throttle and brake; `scripts/step-test.sh` scores rise time, overshoot, settling and steady error
  - [x] Firmware: CAN receive callbacks, a 50 Hz `k_timer` control thread, PI controller with anti-windup, ECU-side fail-safe, standstill hold
  - [x] Tuned to Kp 0.5, Ki 0.15: 72 → 36 km/h settles in 1.8 s with 0.1 % overshoot and no steady error
- [x] **M5 – Lane keeping**: a second ECU steers the car; shared ECU code; heartbeats and timeout handling
  - [x] The repo is a Zephyr module: `common/ecu` helpers (inputs with their age, CAN setup, sending, the periodic loop); powertrain ported, step test unchanged
  - [x] `LANE` grows to 6 bytes with the road's curvature (`Track::curvatureAt()`)
  - [x] `scripts/up.sh` runs vcan0, the car and every ECU in one terminal; `car_sim --headless`
  - [x] `scripts/lap-check.sh` scores lane error per lap and speed; HUD lane plot and lap stats
  - [x] `ecus/steering`: curvature feedforward + PD at 50 Hz, clamped and rate-limited
  - [x] Fail-safe: 300 ms bridge, then "no command"; powertrain supervises STEER_CMD and stops the car; `--lane-fault` to test it
  - [x] Tuned to kp 0.4, kd 2.04: worst lane error 0.01–0.05 m at 29–90 km/h, stable to 115 km/h without feedforward
- [ ] **M6 – CI**: GitHub Actions builds sim + ECUs, format check, Twister tests
- [ ] **M7 – Polish**: HUD with bus traffic, logging/replay with `candump`, demo video

The current milestone is broken into tasks; later ones get theirs when work
starts. Week-by-week progress is in the [devlog](docs/devlog.md).

## Contributing / conventions

See [CONTRIBUTING.md](CONTRIBUTING.md) for commit messages, branches and
planning.

## License

[MIT](LICENSE)
