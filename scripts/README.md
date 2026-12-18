# scripts

Small helper scripts for development and CI. Conventions:

- Bash, starting with `#!/usr/bin/env bash` and `set -euo pipefail`.
- Work from any directory (they `cd` to the repo root themselves).
- One job per script, a usage comment at the top.

| Script                    | Purpose                                              |
|---------------------------|------------------------------------------------------|
| `build.sh`                | Configure (if needed) and build the simulator into `build/sim` (`--release`, `--debug`, `--clean`) |
| `run.sh`                  | Build incrementally, then run `car_sim` (`--no-build`; `-- <args>` go to the app) |
| `test.sh`                 | Build, then run all tests with CTest (`--verbose` shows passing output too) |
| `vcan-up.sh`              | Load `vcan`, create and bring up `vcan0` (`--down` deletes it; uses sudo) |
| `zephyr-setup.sh`         | Set up or update the west workspace around the repo: venv, Zephyr as pinned in `west.yml`, Python packages, Zephyr SDK (`--no-sdk`) |
| `ecu-build.sh`            | Build `ecus/<name>` for `native_sim` into `build/<name>` (`--pristine`; `-- <west args>`) |
| `ecu-run.sh`              | Build incrementally, then run `ecus/<name>` (`--no-build`; `-- <args>` go to `zephyr.exe`) |
| `up.sh`                   | The whole car in one terminal: creates `vcan0` if missing, builds, runs the sim (CAN mode) and every ECU with `[name]`-tagged output; Ctrl+C stops all (`--only <ecus>`, `--headless`, `--no-build`, `--build-only`, `-- <car_sim args>`) |
| `step-test.sh`            | Cruise-control step test: sends a set-speed profile, records the bus, prints rise time, overshoot, settling and steady error, writes CSV + PNG to `build/step-test/` (`--self-test`, `--help`) |
| `lap-check.sh`            | Lane-keeping check: starts the headless car and the ECUs, drives laps at set speeds, scores the lane error per lap, writes CSV + PNG to `build/lap-check/`; exit 0 = PASS (`--speeds`, `--laps`, `--attach`, `--self-test`, `--help`) |
| `record-gif.sh`           | Record the README GIF: runs the car and ECUs with `car_sim --cruise --record`, then `make_gif.py` turns the frames into `docs/media/demo.gif` (`--speed`, `--at`, `--for`, `--fps`, `--width`, `--out`) |
| `format.sh`               | Run clang-format on all tracked C/C++ files (`--check` for CI, `--staged` for the pre-commit hook) |
| `install-hooks.sh`        | Turn on the repo's git hooks in `.githooks/` (the clang-format pre-commit check); once per clone (`--remove`) |
| `setup-github-labels.sh`  | Create the issue labels used for planning (needs `gh`) |
