# steering ECU

Lane keeping: keeps the car in the centre of the right-hand lane. A
controller runs at 50 Hz on what the car's lane sensor reports and sends the
front-wheel angle back.

| Direction | Frame       | ID    | Rate  | Used for                                              |
|-----------|-------------|-------|-------|-------------------------------------------------------|
| receives  | `LANE`      | 0x210 | 50 Hz | `lateral_offset`, `heading_error`, `curvature`        |
| receives  | `CHASSIS`   | 0x200 | 100 Hz | `wheel_speed` (gains, standstill), `steer_angle` (actual) |
| sends     | `STEER_CMD` | 0x100 | 50 Hz | `steer_angle`, the requested front-wheel angle        |

Layouts and scaling: [common/can](../../common/can/README.md). The offset is
measured from the road's centre line; the right lane's centre is at
−1.75 m. Controlling the speed is the powertrain ECU's job; this ECU only
reads it.

*Status: drives itself, with a fail-safe, tuned for 29–115 km/h.*

A 50 Hz thread reads the latest LANE and CHASSIS frames (`common/ecu`) and
runs [`pd.c`](src/pd.c):

```
delta = atan(L * kappa_lane) - kp * (offset - (-1.75 m)) - kd * heading_error
```

- **Feedforward** for the lane centre's curvature, `kappa / (1 - kappa * target)`:
  the right lane is on the outside of left-handers, so it bends less than the
  road's centre line.
- **PD** on the lane error, with the heading error as the D term
  (`e' = v * heading_error`). On the kinematic model this gives
  `zeta = kd / (2 sqrt(kp L))`, independent of speed, and `wn = v sqrt(kp / L)`.
  Tuned gains: kp 0.4 rad/m, kd 2.04, so zeta 1.0 and wn 0.39 * v (see
  *Tuning* below).
- Clamped to ±0.55 rad (full lock), rate-limited to 1.0 rad/s (the actuator
  does 1.2), starting from the actual wheel angle when it engages.

## Fail-safe

LANE is *usable* when it is at most 100 ms old and its offset and heading
are valid. A missing curvature alone only drops the feedforward.

| State | STEER_CMD | Leaves when |
|---|---|---|
| **engaged** | the PD's request | LANE unusable → bridging |
| **bridging** | the last request, held | LANE usable again → engaged; still unusable after 300 ms → disengaged |
| **disengaged** (also at boot) | "no command" (invalid marker) | LANE usable for 500 ms without a break → engaged, from the actual wheel angle |

- Bridging rides out a short dropout without moving the wheels.
- Disengaging is the honest signal that nobody steers. The car's guard then
  holds the wheel angle, and the **powertrain ECU**, which supervises
  STEER_CMD once it has seen steering active, stops the car (standstill
  hold), and resumes when steering is back.
- STEER_CMD goes out every period in every state, so "no command" (alive,
  not steering) and silence (the ECU is gone) are different. Powertrain
  stops the car for both.
- The re-engage delay keeps a flickering sensor from toggling steering.

To test it, blind the lane camera for a while: `car_sim --lane-fault 15.5,2`
sends LANE with every signal invalid from 15.5 s for 2 s. Measured at
43 km/h:

- **0.2 s fault:** bridged (3.3° held for 220 ms), no reaction from powertrain, worst lane
  error over the lap 0.03 m.
- **2 s fault:** disengaged after 300 ms, the car stopped, and 500 ms after
  LANE returned steering re-engaged and the car drove on. "No command"
  lasted 2.17 s (0.3 → 2.0 + 0.5 s); worst lane error over the lap 0.04 m.

## Tuning

The model says zeta doesn't depend on speed and wn = v sqrt(kp / L) grows
with it. So the questions are how large kp should be, and where the delays
the model leaves out (20 ms period, LANE age, rate limit) take over. Each
run below is one lap per speed with `scripts/lap-check.sh`. The gains were
set per build: `scripts/ecu-build.sh steering -- -DEXTRA_CFLAGS="-DPD_KP=…
-DPD_KD=… [-DPD_FEEDFORWARD=0]"`.

**With feedforward** the PD has little to do, so it hardly matters:

| Gains | 29 km/h | 43 km/h | 58 km/h | 72 km/h | 90 km/h |
|---|---|---|---|---|---|
| kp 0.1, kd 1.0 (first guess) | 0.02 / 0.01 | 0.03 / 0.01 | 0.04 / 0.02 | 0.05 / 0.02 | 0.07 / 0.03 |
| **kp 0.4, kd 2.04 (chosen)** | 0.01 / 0.00 | 0.02 / 0.01 | 0.03 / 0.01 | 0.04 / 0.01 | 0.05 / 0.01 |

(worst / rms lane error, m; all PASS)

**Without feedforward** (`PD_FEEDFORWARD=0`), the PD alone has to hold every
bend: a stand-in for a poor curvature estimate. zeta = 1 throughout
(kd = 2 sqrt(kp L)):

| kp | 43 km/h | 72 km/h | 90 km/h | 101 km/h | 115 km/h |
|---|---|---|---|---|---|
| 0.05 | 2.11 / 0.97, off the road | | | | |
| 0.1 | 1.20 / 0.50 | 1.19 / 0.49 | | | |
| 0.2 | 0.67 / 0.26 | 0.67 / 0.25 | | | |
| **0.4** | 0.38 / 0.13 | 0.37 / 0.13 | 0.36 / 0.13 | 0.39 / 0.11 | 0.37 / 0.12 |
| 0.8 | 0.21 / 0.07 | 0.20 / 0.06 | **unstable**, off the road | | |
| 1.6 | 0.11 / 0.03 | **unstable**, off the road | | | |

What this shows:

- **The error halves each time kp doubles, and doesn't change with speed.**
  The PD lags to the outside of a bend by about `L * kappa / kp`, a distance
  that depends on the road only.
- **Bandwidth sets the limit.** The stable runs have wn up to 12.5 rad/s
  (kp 0.4 at 115 km/h); the unstable ones 14–16 rad/s (kp 0.8 at 90, kp 1.6
  at 72 km/h). There, the delays and the 1 rad/s rate limit cost the damping
  the model promises. Both runs left the road at the hairpin's exit.
- **kp 0.4** is the largest gain with margin over the whole speed range:
  wn 9.8 rad/s at 90 km/h. Beyond that, gain scheduling would be the next
  step: lower kp as speed rises, to keep wn below the limit.

The fail-safe scenarios behave the same with the tuned gains (worst lane
error over the lap 0.02 m for both the 0.2 s and the 2 s fault).

On WSL, `candump` shows STEER_CMD at about 52/s rather than 50: the ECU's
clock runs a few % fast against the sim's (see *Clocks* in the
[powertrain README](../powertrain/README.md)).

## Build and run

```sh
scripts/up.sh                          # vcan0, the car and every ECU in one terminal
scripts/ecu-run.sh steering            # just this ECU (build incrementally and run)
```

To score it, let the lap check drive a few laps (headless car, both ECUs):

```sh
scripts/lap-check.sh                   # 3 laps at 36 km/h; PASS = never more than 0.85 m from the lane centre
scripts/lap-check.sh --speeds 8,12,16 --laps 2 --label my-gains
```

It prints worst and rms lane error, time out of the lane and the longest
`STEER_CMD` gap per lap, and writes a CSV and a plot to `build/lap-check/`.
