# zephyr-can-car-sim

A small car, built the way real cars are: as separate ECUs talking over CAN.
A C++20/OpenGL simulator plays the physical car. It runs the vehicle physics
on a 10 ms tick and publishes wheel speed, steering angle and lane position on
a virtual CAN bus (SocketCAN, `vcan0`). Two **Zephyr RTOS** ECUs, built for
`native_sim`, read those frames and drive: a **cruise-control ECU** (PI,
50 Hz) works the throttle and brake, and a **lane-keeping ECU** (curvature
feedforward + PD, 50 Hz) steers. They share nothing but the bus. Every node
checks the age and validity of what it receives and fails safe when an input
goes stale or invalid. Everything runs on one laptop under WSL2.

![The car drives itself around the track: both ECUs on vcan0, the HUD plots lane error, steering, speed and pedals](docs/media/demo.gif)

*The car at 50 km/h through a fast left-hander, a hairpin and an S-bend,
with nobody at the keyboard. The plots on the right show the lane error,
the steering (requested and actual) and the cruise control.*

<!-- TODO (milestone M6): CI badge -->

## Architecture

```mermaid
flowchart TB
    car["<b>The#160;car</b><br/>sim/#160;·#160;C++20,#160;OpenGL<br/>bicycle#160;model,#160;10#160;ms#160;tick<br/>100#160;ms#160;command#160;timeout<br/>driver#160;HMI,#160;HUD"]
    bus[("vcan0#160;·#160;SocketCAN")]
    pt["<b>Powertrain#160;ECU</b><br/>Zephyr#160;·#160;native_sim<br/>cruise#160;control,#160;50#160;Hz<br/>PI"]
    st["<b>Steering#160;ECU</b><br/>Zephyr#160;·#160;native_sim<br/>lane#160;keeping,#160;50#160;Hz<br/>feedforward#160;+#160;PD"]

    car -- "CHASSIS · LANE · LAP · CRUISE_SET" --> bus
    bus -- "STEER_CMD · DRIVE_CMD" --> car
    bus -- "CHASSIS · CRUISE_SET · STEER_CMD" --> pt
    pt -- "DRIVE_CMD" --> bus
    bus -- "LANE · CHASSIS" --> st
    st -- "STEER_CMD" --> bus
```

- **The car** (`sim/`) is the plant. One loop on the CAN thread reads the
  latest commands, checks them, steps the physics and sends the sensor
  frames, every 10 ms, the way a hardware-in-the-loop rig runs its plant
  model. The main thread only reads the keyboard and draws.
- **The ECUs** (`ecus/`) are Zephyr applications. On `native_sim` each one
  is a Linux process that reaches `vcan0` through Zephyr's own CAN driver, so
  the firmware uses the same `can_send()`/`can_add_rx_filter()` API as on a
  real board. Each one runs a periodic control thread at 50 Hz.
- **The message set** (`common/can/`) is plain C11 pack/unpack code,
  compiled into the simulator and, as a Zephyr module, into every ECU. A
  DBC file describes the same frames for CAN tools.
- **Fail-safes:** the car brakes if commands stop for 100 ms. Each ECU drops
  stale or invalid inputs: the cruise control brakes, and the lane keeper
  holds its last command for up to 300 ms, then sends "no command". The
  powertrain ECU watches `STEER_CMD` and stops the car when steering is
  lost.

## CAN messages

| ID      | Frame        | From → to                          | Period | Signals                                                 |
|---------|--------------|------------------------------------|--------|---------------------------------------------------------|
| `0x100` | `STEER_CMD`  | steering → car, powertrain         | 20 ms  | steering angle (0.0001 rad)                             |
| `0x101` | `DRIVE_CMD`  | powertrain → car                   | 20 ms  | throttle, brake (0.5 % steps)                           |
| `0x200` | `CHASSIS`    | car → powertrain, steering         | 10 ms  | wheel speed (0.01 m/s), steering angle (0.0001 rad)     |
| `0x210` | `LANE`       | car → steering                     | 20 ms  | lateral offset (1 mm), heading error, road curvature    |
| `0x220` | `LAP`        | car → test rigs                    | 100 ms | distance along the track (0.1 m)                        |
| `0x300` | `CRUISE_SET` | driver HMI (sim or test rig) → powertrain | 100 ms | set speed (0.01 m/s)                             |

Commands have the lowest IDs, so they win arbitration. Each ID has exactly
one sender. Signals are little-endian integers with a fixed scale. A value
that is NaN or out of range is sent as an **invalid marker** (e.g.
`0x8000`) rather than clamped, and decodes to NaN, so a broken sensor never
looks like a plausible reading. Byte layouts, ranges and `candump` examples
are in [common/can](common/can/README.md), and the same frames are in
[`car.dbc`](common/can/car.dbc).

## Build and run (WSL2)

Tested on Ubuntu 24.04 under WSL2 on Windows 11. WSLg shows the window.

**1. Clone into a folder of its own.** The repo's parent folder becomes the
Zephyr workspace: `zephyr/`, `modules/` and `.venv/` end up next to the repo.

```sh
mkdir -p ~/dev && cd ~/dev
git clone https://github.com/Balbin1234/zephyr-can-car-sim.git
cd zephyr-can-car-sim
```

**2. The simulator.** CMake fetches SDL3, glad, GLM and Dear ImGui on the
first build.

```sh
sudo apt install build-essential cmake ninja-build git pkg-config python3-jinja2 \
    libx11-dev libxext-dev libxrandr-dev libxcursor-dev libxi-dev libxfixes-dev \
    libxinerama-dev libgl-dev libegl-dev
scripts/run.sh          # build, then drive with the arrow keys or WASD
```

**3. The ECUs (Zephyr).** The Zephyr version is pinned in
[`west.yml`](west.yml). The setup downloads Zephyr, its Python packages and
the Zephyr SDK (about 3 GB, once).

```sh
sudo apt install --no-install-recommends gcc-multilib g++-multilib python3-dev python3-venv \
    device-tree-compiler gperf ccache wget xz-utils file make libmagic1 can-utils
scripts/zephyr-setup.sh
```

**4. The whole car.** One terminal: `up.sh` creates `vcan0` (asks for
sudo), builds what changed, then starts the car and every ECU with tagged
output. Press `+` a few times in the window to set a cruise speed, and the
car drives itself. Ctrl+C stops everything.

```sh
scripts/up.sh
scripts/up.sh -- --cruise 50   # or start with the set speed at 50 km/h
candump -td vcan0              # in another terminal: watch the bus
```

**Checks.** Results go to `build/`:

```sh
scripts/test.sh         # the sim's unit and bus tests (CTest)
scripts/lap-check.sh    # lane keeping: starts the headless car and the ECUs, scores the
                        # lane error per lap; exit 0 = PASS
scripts/record-gif.sh   # record the GIF above

# Cruise-control step test: set-speed steps, scored for rise time, overshoot,
# settling time and steady-state error. The test plays the driver, so the
# car runs without its own HMI:
scripts/up.sh --only powertrain -- --no-hmi   # terminal 1
scripts/step-test.sh                          # terminal 2
```

From PowerShell: `wsl -d Ubuntu-24.04 --cd ~/dev/zephyr-can-car-sim scripts/up.sh`.
More on each part: [sim](sim/README.md), [ECUs](ecus/README.md),
[scripts](scripts/README.md).

## Repository layout

| Path        | Contents                                                          |
|-------------|-------------------------------------------------------------------|
| `sim/`      | The car: physics, CAN node, rendering, HUD (C++20, SDL3, OpenGL 4.5) |
| `ecus/`     | One Zephyr application per ECU: `powertrain`, `steering`           |
| `common/`   | Shared C: the CAN message set (sim and ECUs), ECU helpers          |
| `zephyr/`   | Makes the repo a Zephyr module, so ECUs can use `common/`          |
| `scripts/`  | Build, run and test helpers                                        |
| `docs/`     | The weekly [development log](docs/devlog.md)                       |

## Roadmap

- [x] **M0–M1 Foundations**: repo conventions; SDL3 + OpenGL 4.5 window in WSLg
- [x] **M2 Car on screen**: kinematic bicycle model at 100 Hz, closed two-lane track, follow camera, HUD
- [x] **M3 Virtual bus**: message set in C11 with invalid markers and a DBC; SocketCAN I/O thread (worst send jitter 0.14 ms); physics on the bus's 10 ms tick; safe stop on missing commands
- [x] **M4 First ECU**: cruise control on Zephyr `native_sim`; PI with anti-windup and a fail-safe; 0.9 ms median receive-to-send; 72 → 36 km/h settles in 1.8 s with 0.1 % overshoot
- [x] **M5 Lane keeping**: steering ECU with curvature feedforward + PD; shared ECU code as a Zephyr module; worst lane error 0.01–0.05 m at 29–90 km/h; steering fail-safe supervised by the powertrain ECU
- [ ] **M6 CI**: GitHub Actions builds the sim and the ECUs, format check, Twister tests, the headless lap check
- [ ] **M7 Polish**
  - [x] README with architecture, message table and a demo GIF (`scripts/record-gif.sh`)
  - [ ] HUD with bus traffic, logging/replay with `candump`, demo video

Open points, roughly in order:

- **Tyre grip.** The kinematic model has none, so the car can take an 11 m
  bend at 90 km/h. Next: a lateral-acceleration limit or a dynamic bicycle
  model, then a curve-speed limit in the powertrain ECU.
- **A realistic lane sensor.** `LANE` carries exact values from the map.
  A camera model would add latency, noise and look-ahead, and would mark
  `LANE` invalid off the road so the fail-safe takes over.
- Actuator lag in the sim, and host unit tests for the controllers.

Week by week: the [devlog](docs/devlog.md).

## How I use AI assistance

I built this with Claude (Claude Code) as a pair programmer, and I want to
be clear about the split:

- **I made the design decisions:** the message set (IDs, scaling, invalid
  markers), the control laws, the timeouts and fail-safe behaviour, how the
  pieces are split. I review every change, run the checks myself, and
  merge nothing I can't explain.
- **I wrote** the vehicle physics (the kinematic bicycle model) and the
  cruise-control ECU's control thread and PI controller, and tuned the
  cruise control from step tests.
- **Claude wrote** the plumbing (CMake, scripts, the OpenGL/ImGui front
  end, the test rigs) and, from my specifications, the CAN pack/unpack code
  and most of the lane-keeping ECU.

Almost every commit has a `Co-authored-by: Claude` trailer, because most
changes mix my code and Claude's. The [devlog](docs/devlog.md) says who did
what, week by week.

## Contributing / conventions

See [CONTRIBUTING.md](CONTRIBUTING.md) for commit messages, branches,
planning, formatting and warnings. Our own code builds with
`-Wall -Wextra -Wpedantic -Werror`, and `scripts/install-hooks.sh` turns on
a pre-commit hook that checks clang-format.

## License

[MIT](LICENSE)
