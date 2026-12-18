# powertrain ECU

Cruise control: holds the speed the driver sets. A PI controller runs at
50 Hz, reads the measured speed from the bus and sends throttle and brake
back.

| Direction | Frame        | ID    | Rate   | Used for                          |
|-----------|--------------|-------|--------|-----------------------------------|
| receives  | `CHASSIS`    | 0x200 | 100 Hz | `wheel_speed`, the measured speed |
| receives  | `CRUISE_SET` | 0x300 | 10 Hz  | `set_speed`, the target           |
| receives  | `STEER_CMD`  | 0x100 | 50 Hz  | is anyone steering? (supervision) |
| sends     | `DRIVE_CMD`  | 0x101 | 50 Hz  | `throttle`, `brake`               |

Layouts and scaling: [common/can](../../common/can/README.md).

**Steering supervision.** Once a valid STEER_CMD has been seen, a STEER_CMD
that turns into "no command" or is silent for 100 ms means nobody steers the
car: powertrain aims for standstill, as without a set speed, and resumes
when steering is back. Until steering has been seen (a run without the
steering ECU, such as the step test) the check stays out of the way.

## Build and run

```sh
scripts/vcan-up.sh                     # once per WSL boot
scripts/ecu-run.sh powertrain          # build (incrementally) and run; Ctrl+C stops it
scripts/ecu-build.sh powertrain --pristine   # full rebuild, e.g. after adding a boards/*.conf
```

With the sim: `scripts/run.sh -- --can` in another terminal, then `+`/`-`
in the sim window change the set speed. The HUD plots set speed, speed,
throttle and brake over the last 20 s.

To measure the response, let the step test play the driver instead:

```sh
scripts/run.sh -- --can --no-hmi       # terminal 1: the sim, without its own CRUISE_SET
scripts/ecu-run.sh powertrain          # terminal 2
scripts/step-test.sh --label kp0.3     # terminal 3: rise time, overshoot, settling, error + PNG
```

## Files

| File                       | What it is                                                     |
|----------------------------|----------------------------------------------------------------|
| `CMakeLists.txt`           | The app: `src/` plus `common/can/car_can.c`                     |
| `prj.conf`                 | Kconfig for every board: CAN, 1 kHz kernel tick, logging        |
| `boards/native_sim.overlay`| Devicetree: the CAN controller is the host's `vcan0`            |
| `boards/native_sim.conf`   | Kconfig for native_sim only: sync with real time every 1 ms     |
| `src/main.c`               | CAN receive, the 50 Hz control thread, the fail-safe            |
| `src/pi.c`, `src/pi.h`     | The PI controller with anti-windup (pure C, no Zephyr)          |

## native_sim notes

`zephyr.exe` is an ordinary Linux process. Zephyr's threads run inside it,
one at a time, on simulated time that is slowed down to the host's clock.

- **Latency.** Simulated time is lined up with real time only every
  `--rt-period` (10 ms by default) and runs in bursts in between, and the
  CAN driver polls the socket every 1 ms of *simulated* time. With the
  defaults a frame waited 0–9.5 ms; with a 1 kHz tick and a 1 ms rt-period
  (both set here) the measured receive-to-send time is 0.9 ms median,
  1.9 ms max.
- **Clocks.** native_sim follows `CLOCK_MONOTONIC_RAW`; the sim and
  `candump` use `CLOCK_MONOTONIC`/`CLOCK_REALTIME`, which time sync slews
  under WSL. Measured: the ECU's 20 ms period shows up as 18.9 ms on the
  bus (MONOTONIC runs 5 % slow against RAW). Like two real ECUs with their
  own crystals, just with a much bigger drift.
- **RX callbacks** run in the driver's receive thread here, but in an
  interrupt on real hardware: keep them short and never block in them. A
  `can_send()` without a TX callback waits for the send to complete, which
  this same thread reports, so calling it from an RX callback deadlocks
  the bus.
- Run options: `build/powertrain/zephyr/zephyr.exe --help`, e.g.
  `--can-if=vcan1`, `--stop_at=10` (seconds).
