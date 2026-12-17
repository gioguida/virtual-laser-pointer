# Rules for code agents — Virtual Laser Pointer mini-project

This file is read automatically by Claude Code and by Antigravity (`agy`). It is the only agent rule file:
do not create `CLAUDE.md` or `GEMINI.md` (a `CLAUDE.md` would make Claude Code ignore this file).

Read `BLUEPRINT.md` before doing anything. It holds the decisions (D1–D16) and the milestone plan.
The long, explained version for humans is `private_docs/Project_Guide.pdf` (git-ignored, local only).
The step-by-step build guide (lab-handout style, Parts 1–11 = milestones M0–M5) is
`private_docs/Implementation_Handout.pdf`; implementation details it fixes are recorded as R1–R9 in §11 of the blueprint.

## Repository
- This repo (GitHub `virtual-laser-pointer`, local folder `Project/`) contains everything: plan, prompt log,
  firmware, host code, docs, report. `private_docs/` is git-ignored (course brief, guide): read it, never commit it.
- Never commit course material (brief, lecture slides, datasheets, lab handouts) or secrets; `.gitignore` covers them.
  Do not use `git add -f` to override it.
- Do not commit or push unless the owner asks; end a session with a summary of the changed files.

## Decisions
- Implement against the decisions in `BLUEPRINT.md`. If a task seems to need a different decision,
  stop, explain the conflict and the options, and wait for the owner. Never change a decision silently.
- Work on one milestone at a time (§6 of the blueprint). Do not start stretch items (M4) unless asked.

## Prompt log
- Every prompt that produces code, a decision, or a measurement is logged in `prompts/`
  following `prompts/README.md`. At the end of a session, append the session's prompt(s) and a
  3-line outcome, and update `prompts/INDEX.md`.
- Label every entry with **your own** agent code: Claude Code → `cld`, OpenAI Codex → `cdx`,
  Antigravity → `agy`. The label goes in the file name (`NNNN_YYYY-MM-DD_<agent>_slug.md`), the title,
  the `Agent` field and the `Agent` column of `INDEX.md`. Take the next free number from `INDEX.md`
  (numbers are shared by all agents).

## Firmware
- CubeMX-generated files (`firmware/LaserPointer/Core/`, `.ioc`): edit only inside
  `/* USER CODE BEGIN */ … /* USER CODE END */` blocks. Peripheral configuration changes are done by
  the owner in CubeMX: list the exact settings to change instead of editing generated init code.
- The firmware keeps the lab project layout (LAB09 style): CubeMX files in `Core/`, `Drivers/`, `cmake/`;
  all our code in `firmware/LaserPointer/Application/`; third-party code (only if needed) in `Libs/`.
  New `.c` files are added under `target_sources` in `CMakeLists.txt`, as in the labs.
- **Algorithm files** in `Application/` (`tilt.c`, `compfilter.c`, `mapping.c`, `calib.c`) are pure C99: they never include
  `main.h`, HAL or CMSIS device headers, and keep no globals beyond a state struct passed in.
  Each gets a host test in `tests/` that compiles it alone with gcc on the PC (this also catches a stray HAL include).
- The sample rate is defined once (`IMU_ODR_HZ` in `Application/config.h`); Δt and every rate-dependent
  constant are derived from it, so switching 120 ↔ 240 Hz is a one-line change.
- No float `printf`: format scaled integers.
- Profiling uses the DWT macros in `Application/profile.h`, around the algorithm call only.
- Build/flash with the lab `justfile` (`just configure`, `just build`, `just flash`). The owner is on Windows;
  the serial port is a `COMx` port.

## Numbers
- Never write a performance or energy number that was not measured. Every measured number goes into
  `docs/measurements.md` with date, firmware commit, clock frequency, mode, and procedure.
- Estimates must be labelled as estimates.

## Report
- The course forbids LLM-written report text. Agents may produce tables, plots, number checks and
  code snippets for the report, but never report prose.

## Style
- Small, reviewable changes; explain each change in plain words. Keep comments short and factual.
