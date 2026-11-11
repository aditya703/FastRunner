# Progress Log

Newest entry at the bottom. Each entry has these fields: date · milestone · what changed · results (numbers) · open problems · next step.

---

## 2026-11-11 · Setup (pre-D1)

- **What changed:** project scaffolded for Claude Code. Files: `CLAUDE.md`, spec, decision log, params YAML (paper Tables I/II plus placeholders), `scripts/sim.sh`, skills `/session-start`, `/sim`, `/session-wrap`, subagent `results-reviewer`.
- **Results:** none yet.
- **Open problems:**
  - spring parameters are unpublished (see spec §4);
  - Achilles closed-loop support is unverified;
  - the CAD Pack-and-Go folder hasn't been added (only the `.SLDASM` is here).
- **Next step (D1, M0):**
  1. `gz sim --versions` and confirm 10.x;
  2. `git init` and a first commit;
  3. create `.venv` and install requirements;
  4. build a "hello" System plugin and load it in a minimal world;
  5. Bansal: email the IHMC authors about the spring parameters.
