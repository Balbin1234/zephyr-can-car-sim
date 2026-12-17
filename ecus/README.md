# ECUs

One Zephyr application per ECU. Each folder is self-contained and builds on
its own with `west build`.

```
ecus/
└── <name>/              e.g. powertrain, brake, body
    ├── CMakeLists.txt   find_package(Zephyr) + sources
    ├── prj.conf         Kconfig options (CAN, logging, ...)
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

Build and run (after `scripts/zephyr-setup.sh`, see the top-level README):

```sh
scripts/ecu-run.sh <name>                                   # build + run
west build -b native_sim ecus/<name> -d build/<name>        # the same build by hand (venv active)
```

The Zephyr tree itself (`zephyr/`, `modules/`, `.west/`, `.venv/`) lives
**outside** this repository, in the surrounding west workspace; `west.yml`
in the repo root pins its version.

Zephyr looks up `boards/<board>.conf` and `.overlay` files when a build
directory is first configured: after adding one, build once with
`--pristine`.

| ECU                        | Job                                         |
|----------------------------|---------------------------------------------|
| [powertrain](powertrain/)  | Cruise control: PI speed controller, 50 Hz  |
