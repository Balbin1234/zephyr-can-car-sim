# common/can

The CAN message set shared by the simulator and the ECUs.

| File          | Contents                                                        |
|---------------|-----------------------------------------------------------------|
| `car_can.h`   | IDs, lengths, periods, message structs, pack/unpack prototypes  |
| `car_can.c`   | Scaling, invalid markers, little-endian byte packing            |
| `car.dbc`     | The same frames for tools (DBC decoders, SavvyCAN)              |
| `CMakeLists.txt` | The `car_can` static library (C11, `-Wconversion`)           |

Checked by `sim/tests/car_can_test.cpp` (exact bytes, round trips, limits,
invalid input, framing, and that `car.dbc` matches the header).

## Frames

| Frame       | ID    | Bytes | Period          | Sender | Signals                          |
|-------------|-------|-------|-----------------|--------|----------------------------------|
| `STEER_CMD` | 0x100 | 2     | 20 ms (50 Hz)   | ECU    | `steer_angle`                    |
| `DRIVE_CMD` | 0x101 | 2     | 20 ms (50 Hz)   | ECU    | `throttle`, `brake`              |
| `CHASSIS`   | 0x200 | 4     | 10 ms (100 Hz)  | sim    | `wheel_speed`, `steer_angle`     |
| `LANE`      | 0x210 | 4     | 20 ms (50 Hz)   | sim    | `lateral_offset`, `heading_error`|
| `LAP`       | 0x220 | 2     | 100 ms (10 Hz)  | sim    | `distance`                       |
| `CRUISE_SET`| 0x300 | 2     | 100 ms (10 Hz)  | HMI    | `set_speed`                      |

Commands have the lowest IDs, so they win arbitration; driver inputs have
the highest, since a set speed can wait a frame. Each ID has one sender: a
lane-keeping ECU can own `STEER_CMD` while another owns `DRIVE_CMD`. The
HMI is the sim (the `+`/`-` keys) or, with `car_sim --no-hmi`, a test rig
such as `scripts/step-test.sh`. It sends `CRUISE_SET` even when nothing
changes, so a receiver can tell "unchanged" from "lost".

## Signals

All little-endian, offset 0, unused bytes 0.

| Signal                    | Bytes | Raw    | 1 step     | Valid range        | Invalid marker |
|---------------------------|-------|--------|------------|--------------------|----------------|
| `STEER_CMD.steer_angle`   | 0–1   | int16  | 0.0001 rad | ±3.2767 rad        | 0x8000         |
| `DRIVE_CMD.throttle`      | 0     | uint8  | 0.005      | 0 … 1              | 0xFF           |
| `DRIVE_CMD.brake`         | 1     | uint8  | 0.005      | 0 … 1              | 0xFF           |
| `CHASSIS.wheel_speed`     | 0–1   | uint16 | 0.01 m/s   | 0 … 655.34 m/s     | 0xFFFF         |
| `CHASSIS.steer_angle`     | 2–3   | int16  | 0.0001 rad | ±3.2767 rad        | 0x8000         |
| `LANE.lateral_offset`     | 0–1   | int16  | 0.001 m    | ±32.767 m          | 0x8000         |
| `LANE.heading_error`      | 2–3   | int16  | 0.0001 rad | ±3.2767 rad        | 0x8000         |
| `LAP.distance`            | 0–1   | uint16 | 0.1 m      | 0 … 6553.4 m       | 0xFFFF         |
| `CRUISE_SET.set_speed`    | 0–1   | uint16 | 0.01 m/s   | 0 … 655.34 m/s     | 0xFFFF         |

Angles and offsets are positive to the left (ISO 8855). Throttle and brake
are fractions, so raw 200 = 100 %; raw 201–254 is out of range and also
decodes as invalid.

## Invalid values

The encoder rounds to the nearest step, then checks the range. NaN, ±inf
and anything that rounds outside the range is sent as the marker, and the
decoder turns a marker into `NAN`. Both functions return how many signals
were invalid. A broken sensor therefore reaches the receiver as "invalid",
never as a plausible-looking clamped value. A wrong value that is still in
range can only be caught by plausibility checks at the receiver.

## Example

`CHASSIS` with 12.34 m/s and −0.1 rad: raw 1234 = 0x04D2 and −1000 = 0xFC18,
so `candump` shows

```
vcan0  200   [4]  D2 04 18 FC
```
