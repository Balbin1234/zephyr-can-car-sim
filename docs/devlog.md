# Devlog

A short weekly log: what got done, what I learned, what broke. Newest week
on top. Five minutes every Sunday; link PRs where useful.

Template:

```markdown
## Week NN — YYYY-MM-DD

**Done**
- ...

**Learned**
- ...

**Problems / open questions**
- ...

**Next week**
- ...
```

---

## Week 51 — 2026-12-14 (in progress)

**Done**
- Merged M3 (#10) after going through `common/can`.
- Physics now runs on the bus's 10 ms tick (`CarNode`). One loop on the
  CAN thread reads the commands, runs the fail-safe, steps and hands over
  the sensor readings, which go out in the same tick: the way a
  hardware-in-the-loop rig runs its plant model. The main thread only
  reads the keys and draws snapshots, interpolated between the last two
  steps.
- Late ticks are caught up, at most 25 steps (0.25 s) at once; the rest
  are skipped and counted. F12 now stalls the physics loop for 1 s to
  show it.
- Measured on `vcan0`:
  - 0 of 1154 CHASSIS frames repeat while the car moves (was ~40 %)
  - a command shows up on the bus at most 10.2 ms after it was sent
  - sim time = wall time, and the stats line reads 100 ticks/s, 160 frames/s
- `common/can` and `command_guard.hpp` now follow `.clang-format`.
  `format.sh` only checks tracked files, so they got past the check
  before the M3 commit.
- **M4, the first ECU: cruise control on `native_sim`.**
  - Zephyr v4.5.0 pinned in `west.yml`, with the repo's parent folder as
    the west workspace. `scripts/zephyr-setup.sh` sets it all up (~3 GB
    with the SDK); `scripts/ecu-run.sh powertrain` builds and runs.
  - `CRUISE_SET` (0x300) carries the driver's set speed. The sim sends it
    from `+`/`-`; with `--no-hmi` a test rig plays the driver. The IDs now
    have three priority tiers: commands, sensors, driver inputs.
  - The HUD plots the last 20 s of set speed, speed, throttle and brake.
    `scripts/step-test.sh` plays the driver through 0 → 72 → 36 → 0 km/h
    and scores each step: rise time, overshoot, settling time and steady
    error, plus a CSV and a plot.
  - The firmware: CAN receive callbacks store the latest speed and set
    speed with their arrival time under a spinlock. A 50 Hz `k_timer`
    thread takes one snapshot, runs a PI controller and sends DRIVE_CMD.
    The ECU has its own fail-safe: no valid speed for 50 ms means brake
    0.3, no set speed for 500 ms means aim for 0. At a set speed of 0 the
    brake holds the car.
  - I wrote the firmware following a lab. Claude wrote the receive
    callbacks, finished the fail-safe's command selection, fixed my
    anti-windup and added the standstill hold.

**Tuning the cruise control**

The fun part. Sim with `--no-hmi`, the ECU, and `step-test.sh`; change
the gains, rebuild, run again. Five gain pairs, scored on the same
profile:

| Kp   | Ki   | Damping ζ (model) | 72 → 36: overshoot | settling  | 0 → 72: error after 20 s |
|------|------|-------------------|--------------------|-----------|--------------------------|
| 0.25 | 0.05 | 1.1               | 0.9 %              | 2.6 s     | −0.07 km/h               |
| 0.25 | 0.01 | 2.5               | 0.0 %              | 3.0 s     | 1.26 km/h                |
| 0.25 | 0.2  | 0.55              | **6.6 %**          | 4.6 s     | 0.00 km/h                |
| 0.5  | 0.05 | 2.1               | 0.0 %              | 2.0 s     | 0.25 km/h                |
| 0.5  | 0.15 | 1.2               | 0.1 %              | **1.8 s** | **0.00 km/h**            |

What each run showed:
- **0.25 / 0.05**, the lab's starting point, already met every target
  (≤ 5 % overshoot, ≤ 8 s settling, ≤ 0.3 km/h error).
- **More Ki (0.2)** gave visible overshoot: 6.6 %, over the limit. The
  integral pushes the car past the set speed before the P term can stop
  it.
- **Less Ki (0.01)** never overshot, but it never really arrived either:
  still 1.26 km/h short after 20 s at 72 km/h, and it took 15.6 s to
  settle.
- **More Kp (0.5)** was faster on every step with no overshoot, but left
  0.25 km/h of error on the long step: the same slow tail as Ki 0.01,
  milder.
- **More Kp *and* more Ki (0.5 / 0.15)** kept the speed and lost the
  tail. Best on every metric, so those are the gains now.

The 0 → 72 rise time was about 5 s in every run. Full throttle gives
3.5 m/s², and no gain can beat that: on a big step the car is at its
limit, and the gains only shape the last few km/h.

**Learned**
- Near a steady speed the car is a first-order system, dv/dt ≈ 3.5·u
  minus a little drag. Closing the loop with PI makes it second order:
  `s² + 3.5·Kp·s + 3.5·Ki = 0`. So **Kp adds damping, Ki adds speed and
  springiness**: ζ ≈ 3.5·Kp / (2·√(3.5·Ki)). Below ζ ≈ 0.7 it overshoots,
  which gives a limit for this car: Ki ≲ 3.5·Kp² / 2.
- Too much damping is bad too, just less visibly. At ζ ≈ 2 the response
  splits into a fast part that does most of the work and a slow part
  where the integral finishes the job: a time constant of ~10 s at
  0.5 / 0.05, ~25 s at 0.25 / 0.01. That's the tail. **The knob is the
  ratio of Ki to Kp², not either gain alone.**
- Windup lives in the stored integral, not in the output. My first
  anti-windup always integrated, then removed the I term from the output
  while saturated: the output jumped, and the integral kept growing.
  Conditional integration decides first and only integrates when that
  doesn't push further into the limit.
- Anti-windup had a side effect at standstill. It froze the integral
  during the full-brake stop, so much of the ~8 % throttle from cruising
  at 36 km/h survived. In two runs the car ended on 4–4.5 % throttle,
  creeping at a few cm/s. At a target of 0 the error can't go negative,
  so nothing corrects it. A speed controller has nothing to regulate at 0;
  real cruise controls hand over to a standstill hold, and so does this
  one now.
- No D term needed: the car is first order, P already gives the damping,
  and differentiating a speed that arrives in 0.01 m/s steps at 50 Hz
  would mostly feed noise into the pedals. D earns its place in loops
  with a second integrator, like lane keeping (steering → heading →
  lateral offset).
- `native_sim` only syncs with real time every 10 ms and ticks at 100 Hz
  by default: a frame waited up to 9.5 ms, and in an echo test about half
  the replies were lost. A 1 kHz tick plus `--rt-period=1e-3` brought
  receive-to-send down to 0.9 ms median. Both were needed.
- A blocking `can_send()` from a CAN receive callback deadlocks on
  `native_sim`: the driver's receive thread runs the callback, and it's
  also the thread that would report "sent".
- `native_sim` keeps time on `CLOCK_MONOTONIC_RAW`, the opposite of the
  sim's fix earlier this week, so its 20 ms period shows up as 18.9 ms in
  `candump`. Like two ECUs with their own crystals, just with far more
  drift.
- A spinlock on one core is "interrupts off". It works in an ISR, where a
  mutex can't sleep; on real hardware the CAN callback is an ISR.
- Zephyr's `LOG_*` need a literal format string (no `cond ? "a" : "b"`),
  and `-Wdouble-promotion` wants an explicit `(double)` for every float.
- Board `.conf` files are only picked up when a build directory is first
  configured; after adding one, build with `--pristine`.
- Linux has more than one monotonic clock. `CLOCK_MONOTONIC` is slewed by
  time sync; `CLOCK_MONOTONIC_RAW` isn't. Here WSL's timesyncd was pulling
  the VM clock back, so MONOTONIC ran 3–9 % slower than RAW. SDL's timer
  uses RAW, while `timerfd` and `steady_clock` use MONOTONIC, which is
  where "157 frames/s" and "95 ticks/s" came from. Fix: one clock
  (`steady_clock`) for everything.
- A stepped `CLOCK_REALTIME` shows up as a 2 s "gap" in `candump`
  timestamps, and it ended a `bash` timing loop early. The frames
  themselves were fine.

**Problems / open questions**
- Physics now runs on the CAN thread, so a slow step would delay the
  sends. Not measured yet; worth checking when the model grows.
- The gains are tuned on an ideal actuator: the sim's throttle and brake
  respond instantly. Real ones lag, which costs stability margin, so a
  real car would want softer gains and a limit on how fast the pedal may
  change. Adding actuator lag to the sim would make the tuning honest.
- For Ki 0.2 the model's ζ ≈ 0.55 suggests ~12 % overshoot, but I
  measured 4.5–6.6 %. The linear model ignores the drag curve and the
  pedal limits; it's a guide for which way to turn the knobs, not a
  prediction.
- The standstill hold engages as a step, from ~5 % to 30 % brake at
  0.1 m/s. Invisible in the sim; a real car would ramp it in.
- Every gain change means a rebuild (a few seconds). `--kp`/`--ki`
  options for `zephyr.exe` would make the next tuning session quicker.
- `pi.c` is pure C but has no host unit test yet (M6).

**Next week**
- Open the M4 PR and squash-merge it.
- Plan M5: a lane-keeping ECU (LANE → STEER_CMD), the first loop that
  needs something like a D term.

## Week 50 — 2026-12-08

**Done**
- Changed how I work with Claude: it writes the plumbing (build, GL,
  loop, tests) after I pick the design; I write the vehicle physics, the
  CAN protocol and the firmware, and review everything before it merges.
- Step 1C: `Simulation` and a fixed-timestep loop at 100 Hz, with the
  frame time clamped to 0.25 s and a 60 fps cap since there's no vsync (#5).
- Step 2: renderer with one flat-colour shader, a metre grid and a camera
  that follows the car; the front wheels show the steering angle (#6).
- Step 3: keyboard (arrows/WASD) → `VehicleCommand`, rendering
  interpolated between physics steps, and 13 checks run by
  `scripts/test.sh`. I wrote the kinematic bicycle model, `stepVehicle()`,
  myself; all checks pass and the car drives as expected (#7).
- Moved the lab instructions out of the repo; the code comments explain
  the model directly.
- Step 4: a closed ~443 m two-lane circuit (spline through 13 points)
  with edge lines, a dashed centre line and a start line. The track lives
  in `sim_core`, and the sim reports where the car is on it every step:
  distance along the lap and sideways offset from the centre line (#8).
- Step 5: a HUD drawn with Dear ImGui, showing:
  - speed
  - actual vs requested steering (you can watch the rate limit work)
  - throttle and brake
  - lane offset and lap distance

  It reads a plain `HudData` struct, so later it can show CAN data just as
  easily. **M2 is done.**
- M3, the virtual bus, on Saturday:
  - Picked the design first: throttle/brake commands (the speed controller
    belongs in the ECU, not the "physical car"); frames grouped by sender
    and rate, commands on the lowest IDs; little-endian; an invalid marker
    per signal instead of clamping; an I/O thread for the send rates; a
    safe stop on missing commands; DBC plus a markdown table.
  - `scripts/vcan-up.sh` creates `vcan0`.
  - `common/can`: 5 frames, pack/unpack in C11, `car.dbc`. Claude wrote
    it from my lab spec this time, since I was out of energy; I still have
    to go through it line by line before the merge.
  - In the sim: `CanSocket` (one raw socket), `CanLink` (a thread with a
    10 ms timerfd and `poll()`), `VehicleBus` (the message set on top),
    `C` switches keyboard/CAN, the HUD shows the bus, and `--can` starts
    in CAN mode.
  - Measured on `vcan0`: CHASSIS every 10.00 ms ± 0.05, worst jitter
    0.14 ms, nothing dropped. With `cansend` as the ECU, the car speeds
    up at 50 % throttle and brakes to a stop by itself when the commands
    stop. **M3 is done.**

**Learned**
- Bicycle model: `heading' = v·tan(δ)/L`, so the turning radius is
  `R = L/tan(δ)`: 4.24 m at full lock. Steering sets how fast the heading
  *changes*, which is why a parked car doesn't rotate when you steer.
- The equations give rates; one step is `new = old + rate·dt`. Updating
  speed first and using the new speed for the position (semi-implicit
  Euler) is free and more stable.
- Top speed falls out of the model: drag grows with v², so it ends where
  drag equals drive, `√((aMax − roll)/c) ≈ 48.9 m/s`.
- A `const T&` parameter can't be assigned ("expression must be a
  modifiable lvalue"); copy it into `next` and return that.
- `std::max(0.0, x)` for a one-sided limit, `std::clamp` for both sides;
  both arguments must have the same type.
- Floating-point addition isn't associative: just regrouping the drag
  term changed the last digits of the result. Still deterministic.
- Where the car is on a track = the closest point on the centre line.
  The sign of a 2D cross product (road direction × car offset) says left
  or right. That offset is exactly what a lane-keeping ECU needs.
- Centripetal Catmull-Rom splines pass through every control point and
  don't loop or kink when the points are unevenly spaced.
- Immediate-mode UI (ImGui): every frame you just describe what to show;
  there are no widget objects to keep in sync with the data.
- ImGui's "OpenGL 3" backend means "3.0 or newer". It runs on our 4.5
  context, with its own function loader, and restores the GL state it
  changes.
- Clamping an out-of-range sensor value hides the fault: the receiver gets
  a plausible number. A reserved "invalid" raw value (as J1939 does) keeps
  the fault visible all the way to the ECU.
- A big-endian bug passes every round-trip test, because pack and unpack
  undo each other. Only checks against known bytes catch it.
- Converting a float that doesn't fit into an integer is undefined
  behaviour in C, so the range check has to happen on the float, before
  `lround()`. Every comparison with NaN is false, so `!(in range)` catches
  NaN too.
- A periodic `timerfd` keeps its own schedule: a late wake-up doesn't
  push the later ticks back, so the send rate doesn't drift.
- SocketCAN filters run in the kernel (`CAN_RAW_FILTER`); the sim never
  even sees frames it didn't ask for.
- A fixed send period is a contract (timeouts, bus load), not a promise of
  fresh data.

**Problems / open questions**
- Anti-aliasing on `llvmpipe`: the window-level MSAA request is ignored,
  and an offscreen MSAA buffer works but costs a lot of CPU, so it's off.
- With the HUD, CPU use is ~23% of a core at 60 fps (was ~8–18%), since
  `llvmpipe` draws on the CPU. Fine for now.
- Physics steps at 100 Hz but in bursts once per rendered frame, so about
  40 % of the CHASSIS frames repeat the previous value, and commands wait
  up to ~17 ms for the next frame. Step physics on a 10 ms wall-clock
  tick before M4 closes the control loop.
- The HUD's tx rate reads ~157/s instead of 160/s. `candump` shows the
  true rate. (First guess, a window running a frame long, was wrong: see
  week 51.)
- `vcan0` doesn't survive `wsl --shutdown`; rerun `scripts/vcan-up.sh`.

**Next week**
- Go through `common/can` line by line, then merge M3.
- Step physics on a 10 ms wall-clock tick, so every frame on the bus is
  fresh and commands apply within one step.
- Start M4: the Zephyr workspace and a first ECU on `native_sim` that
  reads CHASSIS/LANE and sends STEER_CMD/DRIVE_CMD.

## Week 49 — 2026-12-01

**Done**
- Planned M2 in five steps: structure and loop, draw the car, kinematic
  bicycle model, closed track, HUD.
- `scripts/build.sh` and `scripts/run.sh`: one command to configure, build
  and run; the Debug/Release choice sticks between builds (#3).
- Step 1A: physics goes in its own `sim_core` library that links only GLM,
  so any SDL or GL include in `src/core/` fails to compile. GLM is fetched
  header-only.
- Step 1B: `platform/Window` owns SDL, the window and the GL context
  (written together with Claude). `main()` has no cleanup code left and
  reports every startup failure from one `catch`.

**Learned**
- If a constructor throws, its destructor does not run, but the members
  already built are destroyed in reverse declaration order. So: one member
  per resource, declared in creation order, and the cleanup is free.
  Measured: a normal exit releases context, window, SDL_Quit; a failed
  context creation releases window, SDL_Quit.
- Members are built in declaration order, never init-list order;
  `-Wreorder` catches a mismatch.
- `std::unique_ptr<T, Deleter>` wraps any C create/destroy pair; with an
  empty deleter struct it is exactly the size of a raw pointer.
- A library's old `cmake_minimum_required` can make its `option()` ignore
  variables set by the parent project (policy CMP0077). Setting
  `CMAKE_POLICY_DEFAULT_CMP0077 NEW` fixes it; check by looking at what
  actually gets built.
- Editing files over `\\wsl.localhost` from Windows can drop the
  executable bit on scripts.

**Problems / open questions**
- WSLg renders with `llvmpipe` (CPU), not the GPU. Fine for 2D, but check
  why before anything heavier.
- Vsync is not supported with that setup (`SDL_GL_SetSwapInterval` fails),
  so the frame rate is uncapped. Handle it in step 1C.
- SDL's configure step warns about missing ALSA; harmless until the sim has
  sound.

**Next week**
- Step 1C: `Simulation` class and the fixed-timestep loop at 100 Hz.
- Then steps 2–5: draw the car, bicycle model with keyboard, track, HUD.

## Week 48 — 2026-11-29

**Done**
- Normalised line endings to LF (`.gitattributes`).
- SDL3 + OpenGL 4.5 core window running in WSLg, with a GL debug callback.
  SDL3 and glad are fetched by CMake, nothing vendored.
- Repo foundations: folder layout, `.gitignore`, `.editorconfig`,
  `.clang-format`, MIT licence, README with roadmap, contribution conventions,
  issue/PR templates.

**Learned**
- ...

**Problems / open questions**
- ...

**Next week**
- Start M2: draw the car and move it with the keyboard.
