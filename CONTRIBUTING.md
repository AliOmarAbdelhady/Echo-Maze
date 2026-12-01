# Contributing to EchoMaze

Thanks for helping. This project drives real hardware, so correctness and safety come before speed.

## Before you start

1. Read [`AGENTS.md`](AGENTS.md): it is the contract for every contributor, human or AI. In particular:
   - confirm the facts your change depends on from **at least two trusted sources** and cite them;
   - never weaken the safety invariants (no auto-arm, latched E-STOP, watchdog, battery cut-off).
2. Set up the environment: [`README.md` → Quick start](README.md#quick-start)
   (macOS details in [`docs/MAC-SETUP.md`](docs/MAC-SETUP.md)).
3. For anything larger than a small fix, open an issue first so the approach can be agreed.

## Workflow

1. Branch from `main`: `git switch -c <area>/<short-description>` (for example `brain/scan-wall-votes`).
2. Make a focused change with tests. Bug fixes need a regression test that fails before the fix.
3. Run the suites for the areas you touched ([`AGENTS.md` §4](AGENTS.md#4-commands)). Behaviour changes in
   motion, scanning or navigation must also be run in the simulator and compared with the maze ground truth.
4. Commit with an imperative subject (`firmware: debounce side-wall votes`), body explaining *why*.
5. Open a pull request and fill in the template. CI (`CI passed`) must be green.

## Style

- C++17 in the firmware, constants in `include/robot_config.h`; generated `pins.h` is never edited by hand.
- Python 3.12 with type hints; `echomaze_brain/core` stays free of ROS imports.
- TypeScript strict mode; keep `apps/web` and `apps/mobile` behaviour in step.
- Formatting follows [`.editorconfig`](.editorconfig).

## Licensing

By contributing you agree that your contributions are licensed under the [MIT License](LICENSE).
