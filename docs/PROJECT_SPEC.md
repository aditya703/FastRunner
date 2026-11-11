# FastRunner in Gazebo: Project Spec

> Reference spec, imported by `CLAUDE.md`. Created 11 Nov 2026. Target: **25 Nov 2026**.

## 1. What this project is

We are replicating, in Gazebo, the planar simulation from:

> S. Cotton, I. M. C. Olaru, M. Bellman, T. van der Ven, J. Godowski, J. Pratt, *"FastRunner: A Fast, Efficient and Robust Bipedal Robot. Concept and Planar Simulation"*, IEEE ICRA 2012, pp. 2358–2364. (`docs/paper/FastRunner_ICRA2012.pdf`)

**FastRunner** is ostrich-inspired: 1.4 m hip height, 30 kg. Each leg has **one** actuator, at the hip. The knee, ankle and three toe joints are driven passively through:
- nonlinear springs,
- a closed-loop "Achilles" four-bar that couples knee → ankle (≈ 1:1.5),
- cable/pulley "tendon networks" that curl and extend the toes.

With **only a sinusoidal hip trajectory and local hip PD control** (no body-state feedback), IHMC's simulation ran from rest to **35.4 km/h**, with:
- ~30% duty factor,
- ~200 ms ground contact,
- CoT ≈ 1.4,
- recovery from a 7.5 cm step-down and ±10% slopes.

**The thesis:** mechanical intelligence (compliance plus passive coupling) replaces active balance control.

**Our model:** `cad/FAST_RUNNER.SLDASM` is a SolidWorks replica built to IHMC's Table I dimensions. It was made on a separate Windows laptop. Gazebo runs on Bansal's Mac.

## 2. Goals and definition of done

| Priority | Goal | Done when |
|---|---|---|
| **P0** | Stable running, hip-only control | Planar model accelerates from rest under Eq. 2 and holds steady running for ≥ 20 s without falling, with no body-state feedback |
| **P0** | Design tool for hardware | Every run logs joint torques, hip power, spring forces/strokes and contact forces, and `analyze.py` turns them into hardware specs (peak/RMS hip torque, peak power, spring force-stroke envelopes) |
| P1 | Paper metrics | Top speed, duty factor, contact time, CoT, step-down and slope results reported side by side with the paper. **35 km/h is a stretch, not a requirement.** |
| P2 (after 25 Nov) | 3D | Free the planar constraint and add lateral balance. **Out of scope for this sprint.** |

## 3. Fixed technical decisions (see `DECISIONS.md` for the log)

| Decision | Choice | Why |
|---|---|---|
| Simulator | Gazebo Jetty (gz-sim 10.x), no ROS | Installed on the Mac; current LTS; ROS adds nothing for an offline study |
| Physics | DART (default) | Change only with evidence |
| Planarity | World → prismatic X → prismatic Z → revolute Y (pitch) → body, via tiny dummy links | The paper's sagittal-plane constraint |
| Leg-leg collisions | Off | Planar legs share a plane; the paper's legs pass through each other |
| Springs, tendons, Achilles | Joint-space model in **one C++ System plugin** | Fast to build and tune; the paper's Eq. 1 is already joint-space (x = f(q)) |
| Hip actuation | Torque-level PD inside the same plugin, tracking Eq. 2 | Runs at physics rate; logs torque/power for CoT and motor sizing |
| Model source | YAML params → generated SDF (Python); CAD supplies mass properties, joint locations and visual meshes | No hand-tuned SDF and no fighting the URDF exporter |
| Collision shapes | Capsules/boxes, plus a sphere at each toe tip | Stable, cheap contacts. Meshes are visual only. |
| Units | SI, radians in code, `_deg` suffix for degrees in YAML | Prevent silent unit bugs |

## 4. Robot parameters (from the paper)

All of these are already in `params/fastrunner.yaml`.

**Table I: one leg** (length and CoM in mm, CoM measured from the parent joint; mass in kg)

| Link | Length | Mass | CoM |
|---|---|---|---|
| Femur | 283 | 2.10 | 153 |
| Tibia | 637 | 1.50 | 242 |
| Achilles | 654 | 0.30 | 327 |
| Foot | 531 | 1.50 | 260 |
| Toe1 | 142 | 0.60 | 71 |
| Toe2 | 106 | 0.45 | 53 |
| Toe3 | 71 | 0.30 | 35 |

**Checks the model must pass:**
- leg = 6.75 kg;
- body = 16.5 kg (55% of 30), size 1.05 × 0.65 × 0.65 m;
- total = 30 kg;
- hip height ≈ 1.4 m.

**Table II: range of motion (deg).** Hip −90…10 · Knee 50…115 · Ankle −155…0 · Toe1 −90…60 · Toe2 −50…60 · Toe3 −30…30.

> ⚠️ The paper does not define the zero reference or sign of these angles. Fix our convention in `docs/conventions.md` (with a sketch) before setting `<limit>`s. Sign errors silently break the springs.

**Elastic elements** (Fig. 2; one leg):

| ID | Name | Spans | Role |
|---|---|---|---|
| A | Knee suspension | femur (above hip) → tibia (above knee) | Nonlinear; **active only in stance**; carries weight and converts stored energy into thrust |
| B | Toe suspension | foot → toe1, cable + pulley across toe joint d | Push-off torque; slack when toes curl back |
| C | Front extensor | body (below/behind hip) → tibia (above knee) | Extends leg at end of backward swing |
| D | Back extensor | body (above/in front of hip) → tibia (above knee) | Extends leg at end of forward swing |
| E | Passive swing spring | femur (above knee) → tibia (below knee) | Retracts leg during swing |
| F | Toe flexion tendon | tibia (below ankle) → toe3, crossing d, e, f | Curls toes when the leg retracts |
| G | Toe extension tendon | tibia (above ankle) → toe3, crossing d, e, f | Extends toes when the leg extends |
| 7 | Achilles four-bar | knee ↔ ankle | Ankle coupled to knee, ≈ 1:1.5 |

**Hip control (Eq. 2):** θ_hip = A·sin(2πft + φ + ψ) + θ₀, with Kp = 100 000 (the paper writes N/rad; treat it as N·m/rad). Values:
- φ = 0 for the left leg and π for the right;
- f ≈ 2 Hz at top speed;
- A and f are ramped slowly (Fig. 4: offset ≈ −40°, amplitude growing to ≈ ±40°);
- start-up: lean forward by swinging one leg for 0.5 s.

**Implementation:** integrate the phase, ϕ(t) = ∫2πf(t)dt, instead of using ψ. It's continuous by construction.

**Paper simulation settings:** RK4 integrator, dt = 1e-5 s, penalty (spring-damper) ground contact.

### The biggest known gap

**The paper publishes no spring stiffnesses, preloads, breakpoints, damping, attachment points or moment arms.** IHMC's code (formerly at ihmc.us/fastrunner) appears to be offline. All elastic parameters are unknowns we derive and tune:

1. **Static first (first principles).** In the rest pose, compute the gravity torque at each passive joint and choose spring preload/stiffness to cancel it. The paper says the robot stands with zero energy use, so this is a hard constraint (`scripts/static_balance.py`).
2. **Then dynamic.** Tune so the leg retracts in mid-swing and extends at the ends of swing (§II-C), then tune for speed.
3. In parallel: Bansal emails the IHMC authors for the parameters or the old code.

## 5. Plugin architecture

Every elastic element (A–G) is the same object:

```
length   L = L(q)                       # spring/cable length from joint angles
force    F = k_i·(L − L0) + b·dL/dt     # piecewise-linear k_i (paper Eq. 1); cables clamp F ≥ 0
torques  τ = (∂L/∂q)ᵀ · F               # virtual work (Jacobian-transpose principle)
```

- **One `ElasticElement` class.** All seven elements are configured from SDF `<plugin>` parameters, which are generated from the YAML, so tuning never needs a recompile.
- **v0 uses constant moment arms:** L = L0 + Σ rⱼ·qⱼ. Upgrade to geometric L(q) from CAD attachment points only if behaviour demands it.
- **Achilles four-bar.** Gazebo's physics backends are believed to support tree-structured models only, so the closed loop may not simulate. **Verify on D2 (30 min).** Default: a stiff virtual coupling, τ_ankle = −k_c·(θ_ankle − g(θ_knee)) − b_c·(…), with g from four-bar closure on CAD geometry (`scripts/fourbar.py`). Fallback: SDF `<mimic>`, if Jetty supports it, as a linear 1:1.5 approximation.
- **Knee suspension A.** v0 uses a contact-triggered latch (engage at touchdown, release at lift-off). Log engagement timing; the hardware target is < 20 ms at up to 3500 N.
- **Interfaces:** `ISystemConfigure` (parse parameters), `ISystemPreUpdate` (apply spring, coupling and hip-PD torques), `ISystemPostUpdate` (CSV logging to `logs/`).
- **Log every N steps:**
  - time; base x, z, pitch; base velocity;
  - all joint q, q̇ and τ;
  - each element's L, F and engaged flag;
  - toe contact flags and normal forces;
  - hip mechanical power.

## 6. Folder layout

```
fastrun/
├── CLAUDE.md                # Claude Code project memory (loads this spec)
├── .claude/                 # settings.json, skills (/session-start, /sim, /session-wrap), agents (results-reviewer)
├── docs/
│   ├── PROJECT_SPEC.md      # this file
│   ├── PROGRESS.md          # session log (always updated)
│   ├── DECISIONS.md         # decision log with reasons
│   ├── conventions.md       # angle zero/sign conventions + sketch
│   └── paper/               # FastRunner PDF
├── cad/                     # SolidWorks Pack-and-Go + exported meshes/mass properties
├── params/fastrunner.yaml   # SINGLE SOURCE OF TRUTH
├── scripts/
│   ├── sim.sh               # run a world (headless by default, --gui for server+GUI)
│   ├── generate_sdf.py      # YAML → models/fastrunner/model.sdf
│   ├── fourbar.py           # Achilles coupling g(θ_knee)
│   ├── static_balance.py    # rest-pose gravity torques → spring preloads
│   ├── sweep.py             # headless parameter sweeps
│   └── analyze.py           # logs → speed, duty factor, contact time, CoT, hardware specs, plots
├── models/fastrunner/       # model.config, model.sdf (GENERATED), meshes/
├── worlds/                  # flat.sdf, stepdown_7p5cm.sdf, slope_up10.sdf, slope_down10.sdf
├── plugins/fastrunner_system/   # C++ System plugin + CMakeLists.txt
├── build/                   # CMake build output (git-ignored); plugin library in build/lib
├── logs/                    # raw CSVs (git-ignored)
├── results/                 # plots, tables, report
└── requirements.txt
```

## 7. CAD → Gazebo pipeline

The CAD's value to the simulation is **mass properties and joint locations**. Meshes are cosmetic and never block physics work.

On the Windows laptop (Bansal):
1. **Pack and Go** the full assembly into `cad/solidworks/`. The `.SLDASM` alone has no geometry; it references the `.SLDPRT` files.
2. For each link, put a coordinate system at the parent joint axis, aligned with `docs/conventions.md`.
3. Record **mass, CoM and inertia tensor about the CoM** (Evaluate → Mass Properties, relative to that coordinate system) into the YAML. Watch the units: SolidWorks often reports g·mm².
4. Export each link as STL/DAE in that frame, in metres, to `models/fastrunner/meshes/`.
5. Record joint origins and spring/tendon attachment points.

Cross-check against Table I and flag any mismatch over 5%.

## 8. Two-week plan

| Days | Milestone | Exit check |
|---|---|---|
| D1 Thu 12 Nov | **M0 Environment:** `gz sim --versions` = 10.x; shapes demo runs; `git init`; `.venv`; minimal "hello" System plugin builds and loads on macOS | Plugin prints from inside a running sim |
| D1–D3 | **M1 Passive model:** YAML → generated SDF; planar constraint; limits; primitive collisions | Mass checks pass; dropped robot collapses plausibly; stable at the chosen dt |
| D2 | Closed-loop test (30 min) | Achilles method decided and logged |
| D3–D5 | **M2 Elastic plugin + static stance:** `ElasticElement`, Achilles coupling, tendons, knee latch, static-balance script | **Stands still for 10 s** with zero hip torque, close to the paper's rest pose |
| D5–D8 | **M3 First running:** Eq. 2 generator + PD; forward-lean start; headless sweeps | Consecutive steps from rest; first steady gait at any speed |
| D8–D11 | **M4 Speed ramp + metrics:** ramp A and f; `analyze.py` (speed, duty factor, contact time, CoT = ∫\|τ·ω\|dt / (m·g·d)) | ≥ 20 s steady running (**P0**); metrics table |
| D11–D13 | **M5 Robustness + hardware specs:** step-down and slope worlds; spec sheet | Pass/fail table; torque, power and spring-envelope plots |
| D14 Wed 25 Nov | **M6 Report** | `results/report.md` + plots |

**If behind schedule, cut in this order:**
1. CAD visual meshes;
2. slope tests;
3. top-speed chasing;
4. geometric L(q).

Never cut logging.

## 9. Known pitfalls checklist

- [ ] Angle sign/zero conventions consistent across YAML, SDF, plugin and paper tables
- [ ] Inertia tensors are about the CoM, in the link frame, in kg·m²
- [ ] Planar-constraint dummy links have tiny but non-zero mass and inertia
- [ ] Leg-leg collisions off; foot-ground contact stiffness, damping and μ set explicitly
- [ ] dt small enough for the stiffest spring and the Kp = 1e5 hip gain (start 0.5 ms; expect ≤ 0.1 ms). Rule of thumb: ω = √(k/m) ≪ 1/dt.
- [ ] Cables only pull (F ≥ 0); knee suspension A engages only in stance
- [ ] Hip PD has a damping term and a logged torque (later, a realistic torque limit)
- [ ] Gait phase is integrated, so there are no jumps when f changes
- [ ] Every result is reproducible from commit + YAML

## 10. Open items

- Achilles closed-loop method (D2)
- Spring/tendon parameters: static balance + tuning; IHMC email pending
- Exact Gazebo version: `gz sim --versions` on D1
- CAD inertias vs Table I masses (at M1)
- CAD Pack-and-Go folder still to be added to `cad/solidworks/`
