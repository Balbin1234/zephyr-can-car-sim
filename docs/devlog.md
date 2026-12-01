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

## Week 49 — 2026-12-01 (in progress)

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
