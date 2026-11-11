# FastRunner → Gazebo

Replicating the planar simulation from IHMC's **FastRunner** paper (ICRA 2012, `docs/paper/FastRunner_ICRA2012.pdf`) in **Gazebo Jetty (gz-sim 10), no ROS**, on Bansal's Mac. FastRunner is an ostrich-like biped with one hip actuator per leg. Everything else is passive: nonlinear springs, an Achilles four-bar and toe tendons. It runs using only a sinusoidal hip trajectory.

**Deadline: Wed 25 Nov 2026** (D1 = Thu 12 Nov).
**Must-haves (P0):** (1) ≥ 20 s steady planar running with hip-only control; (2) logs good enough to produce hardware specs.

The full spec is imported below. It covers parameters, architecture, the plan and pitfalls.

@docs/PROJECT_SPEC.md

## Environment

- macOS, Apple Silicon (arm64). Gazebo installed via Homebrew (`gz-jetty`). Confirm the version on D1 with `gz sim --versions`.
- **You run things yourself**: Python, CMake builds and headless Gazebo. Use `scripts/sim.sh <world> [--iterations N]`. It sets `GZ_SIM_RESOURCE_PATH` and `GZ_SIM_SYSTEM_PLUGIN_PATH`.
- **You cannot see the GUI.** When a judgement needs eyes ("does the gait look right?"), ask Bansal to run `scripts/sim.sh <world> --gui`. macOS requires the server and GUI as separate processes; the script handles that. Otherwise, judge from logs and plots.
- Python: use `.venv` (`python3 -m venv .venv && .venv/bin/pip install -r requirements.txt`).
- Plugin build: `cmake -S plugins/fastrunner_system -B build && cmake --build build`, with the library output in `build/lib`.

## Hard rules

1. `params/fastrunner.yaml` is the **single source of truth**. `models/fastrunner/model.sdf` is **generated**: never hand-edit it.
2. SI units. Radians in code. YAML keys ending `_deg` are degrees.
3. **Gazebo version drift is the #1 code risk.** Before writing CMake, includes or plugin API calls, check the exact Jetty (gz-sim 10) names on gazebosim.org. Never use Gazebo Classic or older gz-sim APIs from memory.
4. No result is claimed without logs or plots. Every reported number comes with its params (git commit + YAML).
5. Any change to a design decision goes in `docs/DECISIONS.md`, with the reason.
6. Protect P0. Nothing in 3D before P0 is met. If behind, use the cut order in the spec.
7. Never commit `logs/` or `build/`. Ask before `git commit` or `git push`.

## How to work with Bansal

- **You build and explain why.** Write complete, runnable code. For each non-trivial choice, give the physical or engineering reason in 1–3 lines. Explain physics and design; don't explain syntax.
- **One check question per milestone.** Ask a short Socratic question about what was just built, and wait for Bansal's answer before moving on. Never quiz trivia. He wants to learn, not to depend on AI.
- Be opinionated: recommend one path. Be honest about guesses, unverified claims and likely misses vs. the paper.
- Casual and direct. No filler, no flattery, no long recaps.
- Small verifiable steps. After each change, run it (or give Bansal the exact command) and say what "good" looks like.

## Session protocol

- Start: `/session-start` (reads PROGRESS and DECISIONS, states today's goal).
- Run and check a sim: `/sim <world> [--iterations N]`.
- End: `/session-wrap` (appends to `docs/PROGRESS.md`, proposes a commit).
- At each milestone exit, or before any number goes to the professors: use the **results-reviewer** subagent for an independent check.
