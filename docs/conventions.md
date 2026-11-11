# Conventions

> **To be filled on D1–D2, before any joint limits or springs are written.** Add a sketch (`docs/conventions.png`) showing the leg in its rest pose with every axis and positive direction.

## Frames
- World: x forward (running direction), y left, z up. The motion plane is x–z; pitch is about +y.
- Link frames: origin at the parent joint axis; local x along the link from parent joint to child joint. *(confirm)*

## Joint angles
| Joint | Zero (q = 0) means | Positive direction | Paper Table II range (deg) | Our range (rad) |
|---|---|---|---|---|
| Hip | TBD | TBD | −90 … 10 | TBD |
| Knee | TBD | TBD | 50 … 115 | TBD |
| Ankle | TBD | TBD | −155 … 0 | TBD |
| Toe1 | TBD | TBD | −90 … 60 | TBD |
| Toe2 | TBD | TBD | −50 … 60 | TBD |
| Toe3 | TBD | TBD | −30 … 30 | TBD |

**Mapping from paper to ours:** write the formula for each joint, e.g. `q_ours = s·(θ_paper − offset)` with s = ±1, and state how it was inferred (Fig. 2, Fig. 4, CAD).

## Units
SI throughout. Radians in code. YAML keys ending `_deg` are degrees and are converted in `generate_sdf.py` only.
