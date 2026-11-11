---
name: sim
description: Run a FastRunner Gazebo world (headless by default) after regenerating the model and rebuilding the plugin if needed, then summarize the log with numbers. Use whenever a change needs testing in simulation.
argument-hint: <world.sdf> [--gui] [--iterations N]
allowed-tools: Bash(scripts/sim.sh *) Bash(bash scripts/sim.sh *) Bash(python3 *) Bash(.venv/bin/python *) Bash(cmake *)
---

Run a simulation and report what happened.

1. **Regenerate** if `params/fastrunner.yaml` or `scripts/generate_sdf.py` changed since the last run: `.venv/bin/python scripts/generate_sdf.py`. Stop on any failed mass/consistency check.
2. **Rebuild** if anything in `plugins/` changed: `cmake --build build` (configure first with `cmake -S plugins/fastrunner_system -B build` if `build/` is missing). Stop on compiler errors and fix them first.
3. **Run:** `scripts/sim.sh $ARGUMENTS`. For a headless run with no `--iterations`, choose a sensible count from `sim.dt` and the duration needed. Example: 20 s at dt = 0.5 ms is 40000.
4. **Analyse** the newest file in `logs/` with `scripts/analyze.py` if it exists. Otherwise do a quick pandas summary: base height over time, forward speed, whether it fell (base z below threshold), and peak hip torque.
5. **Report in ≤ 10 lines:** what was run (world, key params, git commit), the numbers, and pass/fail against the current milestone's exit check.
6. Never describe how the gait *looks*: you can't see it. If that judgement matters, launch `scripts/sim.sh <world> --gui` yourself as a **background** Bash command (`run_in_background: true`; it blocks until the GUI window closes), tell Bansal the window is up and exactly what to look for, then ask what he saw. Don't wait on or poll the background process; it exits when he closes the GUI.

Missing scripts (`generate_sdf.py`, `analyze.py`) are expected before M1/M4. Skip those steps and say so.
