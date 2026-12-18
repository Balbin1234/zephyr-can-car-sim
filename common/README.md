# common

Code and definitions shared by the simulator (`sim/`, C++) and the ECUs
(`ecus/`, C on Zephyr).

Contents:

- [`can/`](can/README.md) – the CAN message set: IDs, payload structs,
  scaling, invalid markers and pack/unpack functions, plus `car.dbc` for
  tools. Single source of truth for the bus protocol. Used by the sim and
  every ECU.
- `ecu/` – building blocks every ECU needs ([`car_ecu.h`](ecu/car_ecu.h)).
  **Zephyr only**, so the sim never builds it.

## ecu/: the shared ECU helpers

The mechanism every ECU needs, none of the policy. What an ECU does when an
input is stale or invalid (its timeouts, its fail-safe) stays in the ECU.

| Piece | What it does |
|---|---|
| `CAR_INPUT_DEFINE`, `car_input_put/get` | The last decoded frame of one kind and when it arrived. The whole frame is stored and read as one, so its signals always belong together. `get` returns the age in ms (`CAR_INPUT_NEVER` before the first frame). Freshness is per frame, validity per signal (NAN). |
| `car_input_fresh` | Something has arrived, at most N ms ago. |
| `struct car_rx`, `car_ecu_can_init` | Device check, one exact-ID filter per received frame, then `can_start()`. |
| `car_ecu_send` | One frame, 10 ms TX timeout, a failure logged with its ID. Not from a receive callback. |
| `car_period_start/wait` | A fixed-rate kernel timer; `wait` returns dt in seconds and logs late wake-ups. |

Each ECU writes a short receive callback per frame (unpack, then
`car_input_put`): the unpack function differs per frame, and calling it
through a shared function-pointer type would be undefined behaviour.
[`ecus/powertrain/src/main.c`](../ecus/powertrain/src/main.c) shows the
whole pattern. The helpers log under the tag `car_ecu`
(`CONFIG_CAR_ECU_LOG_LEVEL`) and return `-errno`.

Constraints for `can/`, because both worlds include it:

- Plain **C11** headers (with `extern "C"` guards), so the C++ simulator and
  Zephyr C code can both use them.
- No dynamic allocation, no OS calls, no Zephyr or SDL includes.
- Fixed-width types (`uint16_t`, not `int`) and explicit byte order for
  anything that goes into a CAN payload.

## How the ECUs get this code

The repository is a **Zephyr module** ([`zephyr/module.yml`](../zephyr/module.yml)):
west finds it because the repo is the workspace's manifest repository, and
Zephyr then reads [`zephyr/Kconfig`](../zephyr/Kconfig) and runs
[`zephyr/CMakeLists.txt`](../zephyr/CMakeLists.txt) in every ECU build. An
ECU switches on what it uses in its `prj.conf`:

```
CONFIG_CAR_ECU=y    # common/ecu: the shared ECU helpers; selects CAR_CAN
CONFIG_CAR_CAN=y    # common/can only: car_can.c + car_can.h
```

Both ECUs use `CONFIG_CAR_ECU=y`.

and its own `CMakeLists.txt` lists only its own sources. The simulator
builds `can/` itself with plain CMake (`add_subdirectory`).
