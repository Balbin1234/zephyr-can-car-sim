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

**Learned**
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

**Next week**
- Start M4: the Zephyr workspace and a first ECU on `native_sim` that
  reads CHASSIS/LANE and sends STEER_CMD/DRIVE_CMD.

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
