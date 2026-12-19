# WorkcellFit

**WorkcellFit v1** is a local Python engine and browser application that finds
robot base placements for a welding seam that stay reachable in one continuous
motion, with optional sampled collision, welding orientation, robustness and
dense path checks.

WorkcellFit answers one engineering question for a fixed welding robot:
**where can the base be mounted so that a whole seam is reachable in one
continuous motion?** It searches a grid of base poses (x, y, z, yaw), solves
inverse kinematics for each seam waypoint, builds a layered graph of the IK
solutions, and keeps only the base poses that pass every waypoint without a
large joint jump between them. It can also check sampled collision against
convex hulls and boxes, welding work-angle and travel-angle limits, dense
continuity, and how often a placement still works when the base and part move
a little.

Version 1 adds a complete browser application on top of the same Python
engine: bundled YAML scenarios, full placement results with check-by-check
explanations, a workcell plan view, robustness experiments and a dense
continuity check. The Python engine remains the single source of truth; the
page only displays what the engine returns.

![WorkcellFit v1 browser application, welding_seam grid search](docs/screenshots/v1/01-welding-grid.png)

*The v1 browser application after a grid search of `welding_seam.yaml`: the
scenario configuration, enabled constraints, plan view, grid and feasible
bases are visible together. Captured from the real page on 18 December 2026.*

The tool is a **screening aid**. It checks kinematics, optional sampled
collision against convex hulls and boxes, and optional welding orientation
constraints. It does not check cycle time or safety. Collision and process
tolerances are sampled, not continuous, and the welding checks are not
industrial welding validation.

## Status

| Area | State |
| --- | --- |
| Transforms, forward kinematics, Jacobian, manipulability | Implemented |
| Numerical IK (own code, NumPy/SciPy) | Implemented |
| UR10e model from the pinned ROS-Industrial description | Implemented |
| Per-waypoint feasibility and joint-limit margin | Implemented |
| Path-continuous IK (layered graph + dynamic programming) | Implemented |
| Dense continuity re-check and tool-deviation report | Implemented; sampled at one spacing, not a proof |
| Monte Carlo robustness with a 95% interval and optional sampled collision | Implemented; sampled trials, approximate interval, observed pass rate |
| Collision screening (convex hulls, boxes, sampled path) | Implemented; distance checked against analytic cases and Python-FCL |
| Welding work-angle / travel-angle constraints | Implemented; sampled angular grid, not industrial welding validation |
| YAML scenarios, CLI, JSON and CSV export | Implemented |
| Browser application: scenarios, full checks, robustness, dense check, plan view | Implemented for the bundled scenarios; see limits below |
| Custom workcell editor: robot search, workpiece box, fixtures, seam on a workpiece face, evaluation options, preview, save/export/import | Implemented; see the custom workcell section and limits below |
| Reachability map, optimizer, second robot | Unimplemented |
| FK, Jacobian and IK against Robotics Toolbox | Implemented validation; UR10e only; IK is numeric and sampled (see `docs/FK_IK_VALIDATION.md`) |
| Public live demo | Prepared, not deployed (`DEPLOYMENT.md`) |

`STATUS.md` gives the state of every feature, with its test and example.
The five states are defined in `AGENTS.md`.

## Documentation

| Document | What it covers |
| --- | --- |
| [`docs/FK_IK_VALIDATION.md`](docs/FK_IK_VALIDATION.md) | Independent FK, Jacobian and IK validation against Robotics Toolbox 1.5.0: method, datasets, results and limits. |
| [`docs/COLLISION_VALIDATION.md`](docs/COLLISION_VALIDATION.md) | Collision distance against closed-form cases and Python-FCL, and what that does not prove. |
| [`PROJECT.md`](PROJECT.md) | Original design record, mathematics, locked decisions and current architecture notes. |
| [`BENCHMARKS.md`](BENCHMARKS.md) | Measured runs, settings, runtimes, reproducibility commands and browser/API parity. |
| [`STATUS.md`](STATUS.md) | Feature status table with tests, examples and limits. |
| [`DEPLOYMENT.md`](DEPLOYMENT.md) | Hosting options, environment variables, limits and safety measures. |
| [`AGENTS.md`](AGENTS.md) | Contributor guide, conventions and testing rules. |

Collision screening runs locally without PyBullet: link meshes become convex
hulls, fixtures are boxes, and GJK gives the distance (see `PROJECT.md` 16.4).
A path is checked at its waypoints and at sampled joint states between them.
The result is sampled, not a continuous guarantee. Every export states what
was and was not checked.

## Quick start

Python **3.11** is required (tested on 3.11.9). The runtime needs `numpy`,
`scipy` and `pyyaml`; `pytest` and `ruff` are in the `dev` extra. All commands
run from the repository root, because the example scenarios and the UR10e
description live there.

Windows PowerShell (copy each line):

```powershell
git clone https://github.com/Adwillmakeit/WorkcellFit.git
cd WorkcellFit
py -3.11 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -e ".[dev]"
python scripts/check.py
python -m workcellfit scenarios/welding_seam.yaml --out results
python -m workcellfit.web --open
```

If PowerShell blocks the activation script, run
`Set-ExecutionPolicy -Scope Process Bypass` for that window first, or call
`./.venv/Scripts/python` directly instead of activating.

Windows Git Bash / macOS / Linux:

```bash
git clone https://github.com/Adwillmakeit/WorkcellFit.git
cd WorkcellFit
python3.11 -m venv .venv
source .venv/bin/activate        # Windows Git Bash: source .venv/Scripts/activate
python -m pip install -e ".[dev]"
python scripts/check.py
python -m workcellfit scenarios/welding_seam.yaml --out results
python -m workcellfit.web --open
```

`python scripts/check.py` compiles the sources, runs `ruff` when installed,
runs the test suite, runs the collision cross-check when Python-FCL is present,
runs the FK/Jacobian/IK validation when Robotics Toolbox is present and parses
every file in `scenarios/`. It returns 0 only when every step passes.

## Two ways to use WorkcellFit

### 1. Run WorkcellFit locally through Python (command line)

```bash
python -m workcellfit scenarios/path_seam.yaml --out results
```

Each run prints a summary and writes JSON and CSV files under `results/`
(ignored by Git). More examples:

```bash
python -m workcellfit scenarios/straight_seam.yaml --out results
python -m workcellfit scenarios/collision_seam.yaml --out results
python -m workcellfit scenarios/welding_seam.yaml --out results
python -m workcellfit scenarios/welding_orientation_failure.yaml --out results
python -m workcellfit scenarios/robust_collision_demo.yaml --out results
```

The UR10e description lives in the repository, not inside the Python package.
Run the CLI from the clone, or pass `--robot-dir` with a description folder.

### 2. Open the browser interface locally

```bash
python -m workcellfit.web
```

Open `http://127.0.0.1:8000/` in a browser. Add `--open` to open it
automatically, or choose another port:

```bash
python -m workcellfit.web --host 127.0.0.1 --port 8000 --open
```

The page loads the bundled YAML scenarios through the Python parser. It does
not need Node, a build step or any dependency beyond the Python runtime.

## Browser application (v1)

Choose a scenario from the selector at the top. The scenario description and
the enabled constraints are shown at once; the configuration panel shows the
seam, welding process, collision, path and grid settings from the parsed YAML.

**Placements**

- **Evaluate placement** checks one base pose with every check the scenario
  enables. The result card lists six checks separately: kinematics, joint
  limits, path continuity, process orientation, collision and robustness.
  Each is passed, failed, not checked, not applicable or not evaluated. A
  check that was skipped is never shown as passed.
- **Search grid** runs the full base grid and paints candidates as they finish.
  The grid, best feasible bases, fail counts and cell details use the same
  outcome labels as the JSON/CSV export.
- **Cell detail** lists every yaw at one base x/y with path, process, collision
  and robustness status. **Inspect** evaluates that single placement with the
  full result card.
- **Metric cards** show reach, joint-limit margin, manipulability, maximum
  joint step (path scenarios), collision sample counts and closest clearance.
  Metrics are reported only; they never turn a failure into a pass.
- **Failure explanations** give the affected waypoint and the reason: no IK
  solution, joint-limit margin, collision (with colliding link pairs and
  segment numbers), process orientation, or path discontinuity.

**Workspace**

- The **workcell plan view** draws the seam at the tool position for the part
  pose, fixture footprints, the base grid coloured by outcome, the selected
  base and an optional sampled-reach circle. The top view does not show z.
- Welding orientation failures show the desired torch axis, desired work and
  travel angles, surface normal, tolerances and angle step, derived by the
  Python engine.
- **Collision** shows whether collision is checked, the sampling settings,
  sample and refinement counts, closest clearance and colliding pairs. The
  page says "Collision is not checked" when the scenario has no collision
  block.

**Robustness**

Scenarios with a `robustness` block show controls for trials, seed,
placements and collision. The result shows tested placements, total trials,
successful trials, pass percentage, the 95 % Wilson interval per placement,
failure categories with counts and percentages, runtime, whether collision
and process constraints were enabled, perturbation ranges and the seed. It
also states that the interval is approximate and the threshold is an
acceptance rule.

Collision-enabled trials are much slower than kinematic-only trials. The
server enforces limits (default 100 trials, 5 placements per robustness
request; the Render demo lowers these). A request above a limit gets a clear
error. **The server never reduces a requested trial count.** The page shows no
made-up progress percentage or completion estimate; it shows the elapsed time
only.

**Dense continuity**

Scenarios with a `validation` block can run the dense check. The card shows
the dense factor, which placements were tested out of the feasible set, the
verdict, rejection cause, maximum joint step, tool deviation and runtime, with
the note that a pass is evidence at one spacing, not a proof.

**API endpoints**

| Method and path | Purpose |
| --- | --- |
| `GET /api/health` | Liveness check for hosting. |
| `GET /api/scenarios` | Approved scenario list with constraint flags. |
| `GET /api/scenarios/<id>` | Parsed scenario configuration and plan-view geometry. |
| `GET /api/scenarios/<id>/workcell` | Editable custom-workcell definition copied from an approved scenario. |
| `POST /api/workcells/compile` | Validate and compile a custom workcell, and return preview geometry and YAML. |
| `POST /api/workcells/validate` | Safely reload a YAML export from the custom editor. |
| `POST /api/evaluate` | One base pose with every enabled check. Accepts `{"scenario": id}` or `{"workcell": spec}`. |
| `POST /api/grid` | Newline-delimited JSON stream of grid candidates. |
| `POST /api/robustness` | Robustness experiment with validated overrides. |
| `POST /api/validation` | Dense continuity check. |
| `POST /api/search` | Legacy typed-form grid stream (kept for compatibility). |

**Browser limits**

- The premade selector lists only the bundled example scenarios in
  `scenarios/`. The browser cannot name a server path. Custom workcells are
  defined in the editor form and validated by the server. YAML import accepts
  only files exported by the editor, up to the 32 KiB request body limit.
- The custom editor supports the UR10e only, floor mounting or one fixed
  upright pose, a box workpiece, box fixtures and planar seams on one
  axis-aligned face of the workpiece. Wall mounting is shown as not supported
  and is rejected by the compiler. Saved workcells stay in browser local
  storage; export YAML for a portable copy.
- Every engineering number comes from the Python engine. The frontend does no
  IK, forward kinematics, collision or welding calculations.
- Trial counts above the server limit are rejected, not reduced. In the Render
  demo, `robust_collision_demo.yaml` is not in the curated list because its
  100-trial collision run is slow.
- Collision and welding tolerances are still sampled, not continuous. The
  page repeats these limits; a green cell is not proof of a collision-free
  path or a qualified weld.

## Custom workcell editor

Switch to **Custom workcell** at the top of the page to build a cell from
engineering concepts instead of raw world coordinates:

- **Robot and mounting:** UR10e; floor mounting with a search region in world
  millimetres, or one fixed upright base pose. Wall mounting is listed as not
  supported and the compiler rejects it with a clear message. An advanced
  section holds the TCP centring offset.
- **Workpiece:** a box with length, width and height, a centre and a pose
  (yaw, plus optional roll and pitch). The workpiece frame origin is the box
  centre: +X is length, +Y is width, +Z is height. The box is the collision
  object when collision screening is on; torch-side contact can be allowed.
- **Fixtures and obstacles:** world-frame boxes with a pose, an
  **Participate in collision checking** flag and an optional
  **Allow torch-side contact** flag. Objects that do not participate stay in
  the preview only.
- **Welding seam:** a straight or multi-segment polyline given as `(u, v)`
  millimetres on a named workpiece face (top, bottom, right, left, back,
  front). The face normal is the surface normal and travel follows waypoint
  order. Work angle, travel angle, tolerances, angle step and spin samples are
  editable; with orientation off, tool +Z is the inward face normal.
- **Evaluation settings:** joint-limit margin, IK restarts, seed, path
  continuity, joint-jump limit, collision sampling (self-collision, adaptive
  sampling, clearance threshold), robustness (trials, seed, required rate,
  placements, pose ranges) and dense validation (factor, placements, optional
  tool-deviation gate). All enabled checks run on the existing engine.
- **Preview:** the server compiles the workcell and returns world geometry.
  The page draws a plan view (world XY) and an elevation (world XZ) with the
  workpiece box, fixtures, seam and travel arrow, surface normal, tool +Z
  axis, workpiece frame axes, base candidates, the selected test base and an
  optional maximum-reach circle. Drag the workpiece or a fixture box in either
  view to change X and Y (plan) or X and Z (elevation); the form values follow.
  This is a 2-D preview from real geometry, not a 3-D simulation.
- **Test base pose:** set X, Y, Z and yaw and press **Evaluate placement**.
  **Search grid**, **Run robustness** and **Run dense check** use the same
  scenario API as the premade scenarios.
- **Save and load:** saved definitions live in this browser (`localStorage`).
  **Duplicate to custom** copies a premade scenario into the editor. **Export
  YAML** writes the compiled scenario YAML plus a comment line with the
  editor definition; the file runs in the CLI with the normal parser. **Import
  YAML** reads a file with `yaml.safe_load`, checks that it parses as a
  scenario and that its values match the embedded editor metadata, then
  restores the form. The server never reads a path from the request and never
  builds arbitrary Python objects.

Custom workcell limits: UR10e only; floor or fixed upright pose only (base +Z
vertical); planar seams on one axis-aligned face of a box workpiece; box
fixtures only; no CAD import, CAD seam extraction, robot program, real-time
control or full physics simulation. Duplicating a premade scenario wraps its
seam in a new box (the original part shape is not stored in the scenario) and
keeps its original collision behaviour. Sampled checks remain sampled.

## Screenshots

Custom workcell screenshots were captured from the real page on 19 December
2026 through Edge headless at 1440 px wide. Screenshot 02 is the real result
of evaluating the default custom cell at base (-150, -150) mm after editing
the workpiece height; screenshot 04 shows the unchanged premade
`welding_seam.yaml` grid.

| State | Screenshot |
| --- | --- |
| Custom workcell editor with compiled plan and elevation preview | `docs/screenshots/custom-workcell/01-custom-editor.png` |
| Custom placement result after an edit (feasible, real engine result) | `docs/screenshots/custom-workcell/02-custom-evaluation.png` |
| Custom workcell with an added fixture in both preview views | `docs/screenshots/custom-workcell/03-custom-fixture.png` |
| Premade `welding_seam.yaml` grid unchanged beside the custom mode | `docs/screenshots/custom-workcell/04-premade-welding-seam.png` |

Screenshots 01 to 06 were captured from the real v1 page on 18 December 2026
through the Edge browser at 1440 px wide, except the narrow-screen view at
420 px. Values shown are the real scenario results, including the 20-trial
robustness run. Screenshot 07 is an evidence figure drawn from
`results/kinematics_validation.json`. See "Validation results" for what was
checked.

| State | Screenshot |
| --- | --- |
| Main application and grid search with welding orientation limits | `docs/screenshots/v1/01-welding-grid.png` |
| Orientation failure and detailed explanation | `docs/screenshots/v1/02-orientation-failure.png` |
| Collision screening passed, sample count and clearance | `docs/screenshots/v1/03-collision-seam.png` |
| Robustness results with categories and interval | `docs/screenshots/v1/04-robustness.png` |
| Dense continuity check | `docs/screenshots/v1/05-dense-validation.png` |
| Narrow viewport (420 px) | `docs/screenshots/v1/06-narrow-viewport.png` |
| FK, Jacobian and IK validation evidence (figure from the report JSON) | `docs/screenshots/v1/07-fk-ik-validation.png` |

## Example scenarios

| Scenario | Candidates | What it shows |
| --- | ---: | --- |
| `straight_seam.yaml` | 6 | Basic reach and joint-limit grid, no path or collision. |
| `path_seam.yaml` | 1 | Path-continuous check plus dense re-check (factor 4). |
| `collision_seam.yaml` | 1 | Sampled adaptive collision against a box table; feasible with 9 checked states, 20.7 mm minimum clearance. |
| `welding_seam.yaml` | 3 | Work angle 10° ± 3°, travel angle 10° ± 3°; 2 feasible, 1 `orientation_failure` at x = 0.30 m. |
| `welding_orientation_failure.yaml` | 2 | Explicit desired torch axis ± 2°; 1 feasible, 1 `orientation_failure` at x = 0.45 m. |
| `robust_path_seam.yaml` | 1 | Small robustness example, 5 trials, kinematic only. |
| `robust_compare.yaml` | 3 | Robustness across three placements, 3 trials each. |
| `robust_collision_demo.yaml` | 3 | 2 nominal collision failures, 1 feasible placement; 100 robustness trials with collision and 39 collision failures. |

## Example output

Real output of `scenarios/path_seam.yaml` on the development machine:

```
Scenario: path_seam (ur10e)
Candidates: 1   Feasible: 1
Best feasible: x=0.000 m, y=0.000 m, z=0.000 m, yaw=0.0 deg, pass=100%, min manipulability=0.1363
Collision is not checked. Path continuity is checked, and every waypoint must connect.
Dense continuity (dense path-continuity check (sampled, not a proof))
  Factor: 4   Tool-deviation gate: reported only
  Tested 1 of 1 feasible placements (max 1)
  Placement 0: x=0.000 m, y=0.000 m, z=0.000 m, yaw=0.0 deg
    Waypoints: 3 to 9   Verdict: pass
    Max joint step: 2.86 deg
    Max tool deviation: 0.2091 mm, 0.0000 deg
  Passed 1 of 1   Runtime: 1.16 s total
  A pass means a path exists at this waypoint spacing, not at every spacing. Collision is still not checked.
Wrote results\path_seam.json
Wrote results\path_seam.csv
Wrote results\path_seam_dense.csv
```

These numbers belong to this seam and machine. They are an example, not a
benchmark.

## Scenario file

One YAML file describes one run. A seam is a list of points in the part frame;
the torch axis is where the torch points. `spin_samples` samples the free
rotation of the torch about its own axis.

```yaml
name: path_seam
robot: ur10e

seam:
  waypoints_m:
    - [0.50, 0.00, 0.50]
    - [0.60, 0.00, 0.50]
    - [0.70, 0.00, 0.50]
  torch_axis: [0.0, 0.0, -1.0]
  spin_samples: 6

process:                # optional process-specific constraints
  type: welding
  surface_normal: [0.0, 0.0, 1.0]   # outward normal, part frame
  work_angle_deg: 10.0
  travel_angle_deg: 10.0
  work_angle_tolerance_deg: 3.0
  travel_angle_tolerance_deg: 3.0
  angle_step_deg: 3.0

search:                 # base-pose grid
  x_m: [-0.10, 0.10]
  y_m: [-0.10, 0.10]
  z_m: [0.0, 0.0]
  yaw_deg: [-15.0, 15.0]
  step_m: 0.10
  step_yaw_deg: 15

path:                   # continuous path needed
  max_joint_jump_deg: 40.0
  seeds_per_layer: 2

robustness:             # optional Monte Carlo re-check
  trials: 50
  required_success_rate: 0.95
  base:
    xyz_m: [[-0.01, 0.01], [-0.01, 0.01], [0.0, 0.0]]

validation:             # optional denser re-check
  dense_factor: 4
  max_placements: 1
  # max_tool_deviation_m: 0.001   # uncomment to gate on tool deviation
```

Unknown keys are rejected, so a typo cannot silently change a result. The
`robustness` and `validation` blocks need a `path` block, because both re-run
the path-continuous check.

The `process` block is optional. With `type: welding`, give either nominal
`work_angle_deg` and `travel_angle_deg`, or an explicit desired torch axis in
`seam.torch_axis` (one vector or one per waypoint). Do not give both. Angular
tolerances are symmetric half-widths around the desired axis. Tool `+Z` is the
TCP pointing direction; surface normal is the outward normal, projected
perpendicular to the seam travel tangent. Exact signs and formulas are in
`PROJECT.md` section 16.15 and in each exported `process.conventions` block.

## What is checked, and how well

- **Reach and joint limits.** A waypoint passes when one sampled torch frame has
  an IK solution inside the joint limits, with a 5% margin by default.
- **Path continuity.** A placement passes only when every waypoint connects to
  the next without a joint jump larger than `max_joint_jump_deg`.
- **Welding orientation.** When `process.type: welding` is set, each waypoint
  offers sampled tool axes inside the work-angle and travel-angle limits. The
  grid, path solver, dense validation and robustness all use these limits, and
  the actual TCP axis from forward kinematics is checked at every waypoint.
  A mismatch is reported as failure reason `orientation` (outcome label
  `orientation_failure`, robustness category `orientation_failure`).
- **Collision.** When a `collision` block is present, the path check samples
  waypoints and the joint moves between them, optionally refining near
  obstacles. The report gives sample counts, refined counts and minimum
  clearance. A clear result means no collision was found at the checked
  states; it is not a collision-free guarantee.
- **Dense continuity.** Up to `validation.max_placements` feasible placements
  are checked again on a seam with `dense_factor - 1` extra waypoints per
  segment. The report gives the number of tested placements and the factor; it
  does not cover the other placements or other spacings. It also reports how
  far the tool strays from the straight chord between two dense waypoints while
  the joints interpolate.
- **Robustness.** The base and part poses move by uniform offsets, and the
  whole path check runs again. When a `collision` block is present, every trial
  also runs the sampled collision check; `robustness.collision: false` keeps a
  kinematic-only comparison. Each failed trial is put in one category
  (`kinematic_failure`, `joint_limit_failure`, `path_discontinuity`,
  `orientation_failure`, `collision_failure`, `evaluation_error`) by its first
  blocking reason. The report gives the observed success rate, the category
  counts and a 95% Wilson interval. The interval assumes independent trials, so
  it is approximate; the threshold is an acceptance rule, not a guarantee.

Limits that matter:

- Collision is sampled at the stated settings, and the geometry is simplified.
  A "feasible" path can still pass through a fixture that a sample or a hull
  misses. A scenario without a `collision` block does not check collision at all.
- The free spin of the torch and the welding angular tolerances are sampled
  on finite grids. A missing path or orientation failure means "not found at
  this sampling resolution", not "no physical path".
- The welding constraint gates orientation only. It does not check stand-off,
  torch geometry, heat input, weld quality or a welding code. It is not
  industrial welding validation.
- IK is numerical (damped least squares with restarts). A failure means no
  solution was found, not that none exists.
- The dense check is sampled too. It reduces the chance of a missed
  discontinuity; it does not prove that none exists.
- The DH cross-check in the tests uses numbers from the same URDF data. A
  separate validation compares FK, the geometric Jacobian and IK against
  Robotics Toolbox for Python 1.5.0 on the UR10e only; see
  `docs/FK_IK_VALIDATION.md`. It does not validate other robots, analytic IK
  branches, path-continuous IK or the whole workspace.
- The browser interface covers the bundled scenarios and the custom workcell
  editor with their engine checks. Custom workcells are box geometry with
  planar seams on one workpiece face; wall mounting is rejected; the preview
  is 2-D, not a 3-D simulation. Imported YAML must be an editor export whose
  metadata matches the scenario YAML.

## Validation results

Measured numbers, settings and the commands to repeat them are in
`BENCHMARKS.md`. Results from the v1 work are listed below; the exact machine
output is in `STATUS.md`.

| Check | Result |
| --- | --- |
| Local check (`python scripts/check.py`) | Compile, ruff, tests and all eight scenarios parse; 318 tests passed, 2 optional tests skipped (Python-FCL and Robotics Toolbox are not in the project environment) |
| Web API tests (`tests/test_web.py`) | 20 tests: approved scenarios only, honest check statuses, grid vs CLI export parity, individual vs grid parity, robustness limits (no silent trial reduction), dense check, health/static/error codes, body-size limit, concurrency limit |
| Custom workcell tests (`tests/test_workcell.py`) | 68 tests: analytic workpiece and seam transforms on all six faces, tool orientation, fixture placement and preview, YAML export and safe reload, tampered and unsafe YAML rejection, invalid geometry and pose rejection, all eight premade scenarios duplicated without geometry change, custom evaluation/grid/robustness/dense checks, HTTP routes and limits |
| Custom workcell browser flow (19 December 2026, Edge headless) | Compiled default cell (25 candidates), edited workpiece height 300 to 310 mm and saw the seam world z change from 0.320 to 0.330 m, evaluated base (-150, -150) mm (feasible, 100 %, collision passed with 8 samples, 20.9 mm closest clearance, 7.8 s), added a fixture, exported YAML (3758 characters) and re-imported it (fixture restored), loaded all eight premade scenarios without errors, ran the `welding_seam` grid (2 of 3 feasible); no page errors |
| Clean-clone install (December 2026) | Cloned `feature/v1-product` to a new folder, made a new virtual environment, ran `pip install -e ".[dev]"`, the CLI on `welding_orientation_failure.yaml`, and the web server: `/api/health` returned `status: ok` with 8 scenarios and the page and `/api/scenarios` returned HTTP 200 |
| Convex distance against analytic formulas | 37 deterministic cases match the closed form within numerical round-off |
| GJK against Python-FCL 0.7.0.11 | 82 pairs; 78 agree on the label; the 4 differences are exact-touch contact; 0 false negatives; maximum clearance error 5.6e-17 m |
| Collision-enabled robustness (`robust_collision_demo.yaml`, 100 trials, seed 20261216) | Kinematic only: 100/100; with collision: 61/100, with 39 `collision_failure` trials |
| Welding constraints (`welding_seam.yaml`, `welding_orientation_failure.yaml`) | 2 of 3 and 1 of 2 base candidates feasible; the others fail with reason `orientation` |
| Adaptive sampling demo (`scripts/path_collision_demo.py`) | Uniform 0.100 rad misses the collision; adaptive 0.100 rad and uniform 0.050 rad find it |
| Independent FK validation (Robotics Toolbox 1.5.0, 746 configs, seed 20261218) | Max position error 5.579e-16 m; max orientation error 3.721e-16 rad; no increase near joint limits or with TCP/base frames |
| Independent Jacobian validation (58 configs) | Max linear error 3.281e-10; max angular error 2.039e-10 against central finite differences |
| Independent IK validation (86 reachable, 3 unreachable targets) | 83/86 reachable success (96.5%); 3 near-singular failed searches; all successful solutions inside limits and confirmed by reference FK; all 3 unreachable targets proven outside the 1.627 m reach bound |

Browser and CLI verification of the v1 application, using the real example
scenarios:

| Check | Result |
| --- | --- |
| `welding_seam.yaml` grid in the browser | 2 of 3 bases feasible; 1 orientation failure at x = 300 mm; enabled/not-checked statuses match the scenario |
| Orientation failure details | x = 300 mm placement: kinematics and joint limits passed, process orientation failed at waypoint 1, path continuity not checked, collision not checked, robustness not evaluated |
| `collision_seam.yaml` | 1 of 1 feasible; collision passed with 9 path samples, closest clearance 20.7 mm; process orientation not applicable |
| `welding_orientation_failure.yaml` | 1 of 2 feasible; x = 450 mm orientation failure at waypoint 1 |
| `robust_collision_demo.yaml` grid | 1 of 3 feasible; 2 collision failures; x = 0 feasible |
| Robustness panel (20 trials, seed 20261216, collision on) | 13 of 20 successful (65.0 %), 95 % Wilson interval 43.3 %–81.9 %, 7 `collision_failure` trials (35.0 %), 477 samples (360 refined), verdict fail against the 95 % requirement, ranges and seed shown; see `STATUS.md` |
| `path_seam.yaml` dense check | Ran from the browser; 1 of 1 tested, passed |
| Scenario switching, invalid input, over-limit trials | Switching reloads settings and clears old results; empty base input and over-limit trials show clear error messages |
| Desktop (1440 px) and narrow (420 px) | Both layouts tested in Edge headless; no horizontal page overflow at 420 px |

These results come from one machine, one robot (UR10e) and synthetic
scenarios. They are evidence for this implementation, not a guarantee for a
real cell.

## Deployment and live demo

Deployment support is prepared, but the application is **not publicly deployed
yet** and there is no live demo URL yet. `render.yaml` defines a Render web
service; `Dockerfile` supports any container host; `DEPLOYMENT.md` gives the
exact Render dashboard steps, environment variables, limits and safety
measures. The server respects a host-provided `PORT`, binds to `0.0.0.0` when
asked, serves `GET /api/health` and reads the bundled scenarios and robot data
from the repository checkout.

For a public demo, the Render blueprint shows a curated subset of scenarios
and sets lower limits (20 trials, 1 robustness placement, 1 concurrent heavy
job). The server rejects requests over a limit with a clear message and never
silently lowers a requested trial count. A local run
(`python -m workcellfit.web`) shows all eight scenarios.

Add the live demo URL here only after the deployment succeeds and the URL has
been checked in a browser.

## Checks

```bash
python -m pytest
python scripts/check.py

# optional independent collision check, in a separate environment
python -m pip install ".[validation]"
python scripts/collision_validation.py

# optional FK/Jacobian/IK validation, in a separate environment
python -m pip install roboticstoolbox-python
python scripts/kinematics_validation.py --json results/kinematics_validation.json
```

The collision arithmetic method, results and limits are in
`docs/COLLISION_VALIDATION.md`. The FK/Jacobian/IK method, results and limits
are in `docs/FK_IK_VALIDATION.md`.

Compare kinematic-only and collision-enabled robustness on the same samples:

```bash
python scripts/robustness_collision_compare.py scenarios/robust_collision_demo.yaml \
    --json results/robust_collision_experiment.json
```

The result is in `BENCHMARKS.md` section 6.

## Technologies

- Python 3.11, NumPy and SciPy for numerics, PyYAML for scenario files.
- Own forward kinematics, geometric Jacobian, damped-least-squares IK, GJK
  distance and path-continuous IK over a layered graph. No robotics or
  collision library is used at runtime.
- Standard-library HTTP server (`http.server.ThreadingHTTPServer`) and plain
  HTML, CSS and JavaScript for the browser application. No front-end framework,
  no build step and no extra runtime dependency.
- pytest and ruff for development; GitHub Actions CI on Ubuntu and Windows
  (`.github/workflows/ci.yml`).
- Optional extras: `python-fcl` for independent collision cross-checks,
  `roboticstoolbox-python` as the independent FK/Jacobian/IK validation
  oracle (validation only, tested with 1.5.0 in a separate environment),
  `matplotlib` (no module imports it yet), `pybullet` (not used).
- Deployment: `requirements.txt` pins the tested runtime versions;
  `render.yaml`, `Dockerfile` and `DEPLOYMENT.md` cover hosting.

## Architecture

A run moves through these stages:

1. `robots/` loads the UR10e URDF/XACRO description and joint limits.
2. `tasks/` turns the seam into waypoint frames with sampled spin. When a
   `process:` block is present, `processes/` supplies sampled acceptable tool
   axes.
3. `placement/` checks each base pose on the grid per waypoint (reach and
   joint-limit margin), with optional sampled collision from `collision/`.
4. `pathik.py` solves path-continuous IK on a layered graph of IK solutions
   per waypoint, joined when no joint jumps more than the limit.
5. `validation.py` re-checks feasible placements on a denser seam;
   `robustness.py` perturbs base and part poses and re-runs the check.
6. `scenario.py`, `cli.py` and `export.py` parse input, run the pipeline and
   write JSON/CSV with explicit checked and not-checked lists.
7. `web/` serves the page and JSON API. `web/scenarios.py` exposes only the
   approved bundled scenario ids and parsed configuration; `web/service.py`
   calls the same engine functions as the CLI for single placements, grid
   streams, robustness and dense validation; `web/server.py` handles HTTP,
   body-size limits, concurrency limits and security headers. The frontend
   displays results and draws the plan view; it does no robotics maths.
8. `workcell.py` validates a custom workcell description and compiles it into
   the existing scenario YAML schema, then passes the result through
   `scenario.parse_scenario`. It also exports YAML with a metadata comment,
   safely reloads such exports, copies a premade scenario into the editor and
   computes preview geometry. `web/service.py` exposes compile, validate and
   duplicate APIs and accepts `{"workcell": spec}` on the existing evaluation
   endpoints. `web/static/workcell.js` is the editor front end; it shifts the
   preview on drag and sends the edited values back to the server.

## Layout

```
workcellfit/
  transform.py  SE(3) helpers
  robots/       joint model, URDF and XACRO loading, robot catalog
  kinematics/   forward kinematics, Jacobian, DLS inverse kinematics, manipulability
  placement/    per-waypoint feasibility, base grid
  tasks/        seam, candidate frames and free-spin sampling
  processes/    small process interface and welding angle constraints
  pathik.py     layered graph + dynamic programming
  validation.py dense re-check and tool deviation
  robustness.py Monte Carlo re-check, optional collision and interval
  scenario.py   YAML scenario parsing
  workcell.py   custom workcell validation, compiler, YAML export/reload, premade copy
  cli.py        command line
  export.py     JSON and CSV
  web/          browser application: scenario catalog, service layer, server, static files
scenarios/      reproducible example scenarios
data/robots/    UR10e description and provenance
scripts/        check and measurement scripts
tests/          unit and end-to-end tests, including web API tests
docs/            FK/IK and collision validation reports
docs/screenshots/v1/  screenshots of the v1 browser application and validation figure
docs/screenshots/custom-workcell/  screenshots of the custom workcell editor and premade check
requirements.txt, render.yaml, Dockerfile, DEPLOYMENT.md  deployment support
```

## License

MIT. The UR10e description under `data/robots/ur10e/` keeps its own
BSD-3-Clause license; see `data/robots/SOURCES.md`.

## Background

The design and the locked decisions are in `PROJECT.md`. Weaknesses, planned
work and validation goals are in that file, sections 9 and 16. If you are new
to the project, read `STATUS.md` and `AGENTS.md` first. This project does
not claim a new base-placement method; reachability maps and base placement are
well studied. The contribution is an open, explainable, tested implementation
with stated limits.
