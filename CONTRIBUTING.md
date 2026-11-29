# Conventions

This is a solo project, but it is run as if it had a team: small branches,
reviewed-by-PR merges, readable history. These rules are short on purpose.

## Branches

- `main` is always buildable. Never commit to it directly; everything lands
  through a pull request.
- One branch per issue, short-lived (hours to a few days):

  ```
  <type>/<issue>-<short-description>
  feat/12-bicycle-model
  fix/31-vcan-timeout
  docs/18-architecture-diagram
  ```

- Merge with **squash merge**, then delete the branch. `main` gets one tidy
  commit per PR, and the messy work-in-progress commits on the branch don't
  matter.

## Commit messages

Lightweight [Conventional Commits](https://www.conventionalcommits.org):

```
<type>(<scope>): <summary in imperative mood, ≤ 72 chars, no period>

Optional body: *why* this change, not *what* (the diff shows what).
Wrap at 72 columns.

Closes #12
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

## Planning with GitHub Issues

Three layers, from long-term to day-to-day:

1. **Milestones = roadmap phases** (M2 – Car on screen, M3 – Virtual bus, ...),
   mirroring the roadmap in the README.
2. **Issues = tasks**, each small enough to finish in about a day, with a
   "done when" line. Every issue gets a milestone, a `type:` label and an
   `area:` label. Create them with the *Task* template.
3. **One "Week NN" plan issue per week** (template: *Weekly plan*). Its
   checklist links the 3–6 task issues picked for the week; GitHub ticks
   them off automatically as their PRs close them.

Weekly rhythm:

- **Monday:** open the weekly plan issue, pick tasks from the current
  milestone, keep it realistic.
- **During the week:** branch → PR → squash merge with `Closes #N`.
- **Sunday:** write the devlog entry (`docs/devlog.md`), close the weekly
  issue, move unfinished tasks to next week's plan.

Labels are created by `scripts/setup-github-labels.sh`.
