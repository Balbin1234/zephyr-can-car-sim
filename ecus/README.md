# ECUs

One Zephyr application per ECU. Each folder builds on its own with
`west build`.

```
ecus/
└── <name>/              e.g. powertrain, steering
    ├── CMakeLists.txt   find_package(Zephyr) + this ECU's own sources
    ├── prj.conf         Kconfig options (CAN, logging, the shared code: CONFIG_CAR_CAN, ...)
    ├── boards/          per-board overlays, e.g. native_sim.overlay -> vcan0
    ├── src/
    └── README.md        what this ECU does, which CAN frames it sends/receives
```

Rules of thumb:

- An ECU talks to the rest of the system **only over CAN**. No shared memory,
  no direct calls into `sim/`. That keeps the architecture honest.
- CAN IDs and payload layouts come from `common/`, never hard-coded here.
- Target board during development is `native_sim`, which can attach to the
  host's `vcan0` through Zephyr's native Linux CAN driver.

## Shared code

The repo is a Zephyr module (`zephyr/module.yml` at the root), so every ECU
build can use `common/` without listing its files: `CONFIG_CAR_ECU=y` in
`prj.conf` compiles in the shared ECU helpers in `common/ecu/` (inputs with
their age, CAN setup, sending, the periodic loop) and the message set.
Details: [common](../common/README.md). A build
that finds the module prints `CONFIG_ZEPHYR_CAR_SIM_MODULE=y` in
`build/<name>/zephyr/.config`.

The board files stay per ECU: on real hardware each ECU has its own board
and pins, even though on `native_sim` they are the same.

## Build and run

After `scripts/zephyr-setup.sh` (see the top-level README):

```sh
scripts/up.sh                                               # vcan0 + the car + every ECU, one terminal
scripts/ecu-run.sh <name>                                   # one ECU: build + run
west build -b native_sim ecus/<name> -d build/<name>        # the same build by hand (venv active)
```

The Zephyr tree itself (`zephyr/`, `modules/`, `.west/`, `.venv/`) lives
**outside** this repository, in the surrounding west workspace; `west.yml`
in the repo root pins its version.

Zephyr looks up `boards/<board>.conf` and `.overlay` files when a build
directory is first configured: after adding one, build once with
`--pristine`.

| ECU                        | Job                                                   |
|----------------------------|-------------------------------------------------------|
| [powertrain](powertrain/)  | Cruise control: PI speed controller, 50 Hz            |
| [steering](steering/)      | Lane keeping: holds the right lane from LANE, 50 Hz   |
