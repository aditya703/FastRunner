# Decision Log

Format: `D-NNN | date | decision | why | status`. Never delete an entry. Supersede it with a new one that references the old ID.

| ID | Date | Decision | Why | Status |
|---|---|---|---|---|
| D-001 | 2026-11-11 | Scope: planar first, 3D only after P0 | The paper's results are planar; 2-week deadline | Active |
| D-002 | 2026-11-11 | Gazebo Jetty (gz-sim 10.x) on macOS, no ROS | Installed on Bansal's Mac; offline study needs no middleware | Active (confirmed 2026-11-11: gz-sim 10.6.0, sdformat 16.1, gz-physics 9.6.1, arm64, macOS 26.6) |
| D-003 | 2026-11-11 | Springs, tendons and Achilles modelled in joint space in one C++ System plugin | Fastest to build/tune; matches the paper's Eq. 1 (x = f(q)) | Active |
| D-004 | 2026-11-11 | Model generated from `params/fastrunner.yaml`; SDF never hand-edited | Single source of truth; reproducible tuning | Active |
| D-005 | 2026-11-11 | Planar constraint via prismatic X → prismatic Z → revolute Y chain | Reproduces the sagittal-plane sim | Active |
| D-006 | 2026-11-11 | Leg-leg collisions disabled | Planar legs overlap in the plane | Active |
| D-007 | 2026-11-11 | Hip: torque-level PD (Kp = 1e5) on Eq. 2 with an integrated phase | Paper's controller; continuous trajectory when f changes | Active |
| D-008 | 2026-11-11 | Spring parameters derived via static balance, then tuned | The paper doesn't publish them; IHMC code unavailable | Active |
| D-009 | 2026-11-11 | Work moved from a claude.ai Project to Claude Code in `~/Desktop/fastrun` | Claude can run sims, builds and analysis directly on the Mac | Active |
| D-010 | TBD (D2) | Achilles four-bar method: virtual coupling vs `<mimic>` vs native loop | Depends on the gz-physics closed-loop test | Open |
