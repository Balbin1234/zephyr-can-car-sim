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

Build (once the Zephyr workspace exists):

```sh
west build -b native_sim ecus/<name> -d build/<name>
```

The Zephyr tree itself (`zephyr/`, `modules/`, `.west/`) lives **outside**
this repository, in the surrounding west workspace.
