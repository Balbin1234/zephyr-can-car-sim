# Conventions

This is a solo project, but it is run as if it had a team: small branches,
reviewed-by-PR merges, readable history. These rules are short on purpose.

## Branches

- `main` is always buildable and runnable.
- **Branch + PR** for real work: a roadmap task, anything that takes more
  than one sitting, might break the build, or is an experiment.
- **Commit directly to `main`** only for trivial, obviously-correct changes:
  typos, devlog entries, ticking a roadmap box, a tested one-line config
  tweak. Test: *could this commit leave `main` broken?* If yes, branch.
- One branch per task, short-lived (hours to a few days), usually with
  several commits that get squashed on merge:

  ```
  <type>/<short-description>
  feat/bicycle-model
  fix/vcan-timeout
  docs/architecture-diagram
  ```

  If the task has an issue, put its number first: `fix/31-vcan-timeout`.

- Merge with **squash merge**, then delete the branch. `main` gets one tidy
  commit per PR, and the messy work-in-progress commits on the branch don't
  matter.

## Commit messages

Lightweight [Conventional Commits](https://www.conventionalcommits.org):

```
<type>(<scope>): <summary in imperative mood, ≤ 72 chars, no period>

Optional body: *why* this change, not *what* (the diff shows what).
Wrap at 72 columns.

Closes #12   (only if there is an issue)
```

| type       | use for                                        |
|------------|------------------------------------------------|
| `feat`     | new behaviour                                  |
| `fix`      | bug fix                                        |
| `refactor` | restructuring without behaviour change         |
| `perf`     | performance work                               |
| `test`     | adding or fixing tests                         |
| `docs`     | documentation only                             |
| `build`    | CMake, west, dependencies                      |
| `ci`       | GitHub Actions                                 |
| `chore`    | anything else (tooling, formatting, cleanup)   |

**Scopes:** `sim`, `common`, `scripts`, `docs`, `ci`, or the ECU name
(`powertrain`, `brake`, ...). Leave the scope out if a change spans
everything.

Examples:

```
feat(sim): add kinematic bicycle model
fix(brake): ignore stale wheel-speed frames after bus-off
build(sim): bump SDL3 to release-3.4.20
docs: add CAN message table to README
```

The PR title follows the same format, because it becomes the squash commit.

## Code style

- Formatting is decided by `.clang-format` (needs `sudo apt install
  clang-format`, version 18 or newer); `scripts/format.sh` rewrites every
  C/C++ file to match. No style discussions beyond that file.
- **Pre-commit hook:** run `scripts/install-hooks.sh` once per clone. Git
  then refuses a commit whose staged C/C++ files aren't formatted and shows
  the diff; fix with `scripts/format.sh`, `git add`, commit again.
  `git commit --no-verify` skips it for one commit.
- Whitespace basics for every file type come from `.editorconfig`.
- **Warnings are errors** in our own code, sim and ECUs alike:
  `-Wall -Wextra -Wpedantic -Werror`, plus `-Wconversion -Wsign-conversion`
  for `common/can`. Third-party code is excluded: the sim's dependencies are
  SYSTEM includes, and Zephyr's kernel, drivers and headers keep Zephyr's
  own flags. When a newer compiler adds warnings, they can be let through
  while the code is fixed:
  `cmake -B build/sim -DCAR_SIM_WARNINGS_AS_ERRORS=OFF` (sim),
  `scripts/ecu-build.sh <name> -- -DCONFIG_CAR_SIM_WARNINGS_AS_ERRORS=n` (ECU).
  Both stick in that build folder until set back (`ON` / `=y`) or the
  folder is rebuilt from scratch (`--clean` / `--pristine`).

## Planning

Keep planning light; the time belongs to the project.

- **The README roadmap is the to-do list.** Each milestone (M2, M3, ...)
  has a checklist of concrete tasks; tick them off as they merge.
- **`docs/devlog.md` is the weekly record.** Five minutes on Sunday: what got
  done, what I learned, what's next.
- **GitHub Issues are optional.** Use one when something needs to be
  remembered or discussed outside the code: a bug that can't be fixed right
  away, an idea for later, or a task big enough to need notes. Templates
  for tasks and bugs exist, and `scripts/setup-github-labels.sh` creates
  the labels.

The per-task loop, all in the terminal:

```sh
git switch -c feat/draw-car
# ...code, commit...
git push -u origin HEAD && gh pr create --fill
gh pr merge --squash --delete-branch
git switch main && git pull
```
