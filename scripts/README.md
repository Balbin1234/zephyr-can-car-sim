# scripts

Small helper scripts for development and CI. Conventions:

- Bash, starting with `#!/usr/bin/env bash` and `set -euo pipefail`.
- Work from any directory (they `cd` to the repo root themselves).
- One job per script, a usage comment at the top.

| Script                    | Purpose                                              |
|---------------------------|------------------------------------------------------|
| `format.sh`               | Run clang-format on all tracked C/C++ files (`--check` for CI) |
| `setup-github-labels.sh`  | Create the issue labels used for planning (needs `gh`) |

Planned: `vcan-up.sh` (create `vcan0`), `run-all.sh` (start sim + ECUs).
