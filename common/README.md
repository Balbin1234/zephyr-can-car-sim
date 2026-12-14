# common

Code and definitions shared by the simulator (`sim/`, C++) and the ECUs
(`ecus/`, C on Zephyr).

Contents:

- [`can/`](can/README.md) – the CAN message set: IDs, payload structs,
  scaling, invalid markers and pack/unpack functions, plus `car.dbc` for
  tools. Single source of truth for the bus protocol.

Constraints, because both worlds include these files:

- Plain **C11** headers (with `extern "C"` guards), so the C++ simulator and
  Zephyr C code can both use them.
- No dynamic allocation, no OS calls, no Zephyr or SDL includes.
- Fixed-width types (`uint16_t`, not `int`) and explicit byte order for
  anything that goes into a CAN payload.
