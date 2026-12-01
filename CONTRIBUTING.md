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

- Formatting is decided by `.clang-format`; run `scripts/format.sh` before
  pushing. No style discussions beyond that file.
- Whitespace basics for every file type come from `.editorconfig`.
- Build with warnings on (`-Wall -Wextra -Wpedantic`); aim for zero.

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
