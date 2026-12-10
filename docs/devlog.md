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

## Week 50 — 2026-12-08 (in progress)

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

**Problems / open questions**
- Anti-aliasing on `llvmpipe`: the window-level MSAA request is ignored,
  and an offscreen MSAA buffer works but costs a lot of CPU, so it's off.
- With the HUD, CPU use is ~23% of a core at 60 fps (was ~8–18%), since
  `llvmpipe` draws on the CPU. Fine for now.

**Next week**
- Start M3, the virtual bus: a `vcan0` setup script, the CAN message
  definitions in `common/can` (mine to write), and SocketCAN in the sim.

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
