# WorkcellFit

WorkcellFit is a small Python engine that answers one question for a fixed
welding robot: **where can the base be mounted so that a whole seam is
reachable in one continuous motion?**

It searches a grid of base poses (x, y, z, yaw), solves inverse kinematics for
each seam waypoint, builds a layered graph of the IK solutions, and keeps only
the base poses that pass every waypoint without a large joint jump between
them. It also moves the base and part a little, re-runs the check, and reports
how often the placement still works.

The tool is a **screening aid**. It checks kinematics, optional sampled
collision against convex hulls and boxes, and optional welding orientation
constraints. It does not check cycle time or safety. Collision and process
tolerances are sampled, not continuous, and the welding checks are not
industrial welding validation.

![WorkcellFit local browser viewer](docs/screenshots/viewer-overview.png)

*The local browser viewer. It checks one typed seam, one base pose or a base
grid, with optional collision against one table box.*

## Status

| Area | State |
| --- | --- |
| Transforms, forward kinematics, Jacobian, manipulability | Implemented |
| Numerical IK (own code, NumPy/SciPy) | Implemented |
| UR10e model from the pinned ROS-Industrial description | Implemented |
| Per-waypoint feasibility and joint-limit margin | Implemented |
| Path-continuous IK (layered graph + dynamic programming) | Implemented |
| Dense continuity re-check and tool-deviation report | Partially implemented |
| Monte Carlo robustness with a 95% interval and optional sampled collision | Partially implemented |
| Collision screening (convex hulls, boxes, sampled path) | Implemented; distance checked against analytic cases and Python-FCL |
| Welding work-angle / travel-angle constraints | Implemented; sampled angular grid, not industrial welding validation |
| Reachability map, optimizer, second robot | Unimplemented |
| FK/IK against an independent oracle | Unverified |
| Local web viewer | Partially implemented |

`STATUS.md` gives the state of every feature, with its test and example.
The five states are defined in `AGENTS.md`.

Collision screening runs locally without PyBullet: link meshes become convex
hulls, fixtures are boxes, and GJK gives the distance (see `PROJECT.md` 16.4).
A path is checked at its waypoints and at sampled joint states between them.
The result is sampled, not a continuous guarantee. Every export states what
was and was not checked.

## Quick start

Python 3.11 is required. The runtime needs `numpy`, `scipy` and `pyyaml`.
`pytest` and `ruff` are in the `dev` extra.

```bash
python -m venv .venv

# Windows
./.venv/Scripts/activate
# macOS or Linux
source .venv/bin/activate

python -m pip install -e ".[dev]"

python -m workcellfit scenarios/path_seam.yaml --out results
python -m pytest
```

More example scenarios:

```bash
python -m workcellfit scenarios/straight_seam.yaml --out results
python -m workcellfit scenarios/collision_seam.yaml --out results
python -m workcellfit scenarios/robust_collision_demo.yaml --out results
python -m workcellfit scenarios/welding_seam.yaml --out results
python -m workcellfit scenarios/welding_orientation_failure.yaml --out results
```

Each run writes JSON and CSV files under `results/`. `results/` is ignored by
Git.

The UR10e description lives in the repository, not inside the Python package.
Run the tool from the clone, or pass `--robot-dir` with a description folder.
The run writes `results/path_seam.json`, `results/path_seam.csv` and
`results/path_seam_dense.csv`. The versions used for the numbers in this file
are listed in `STATUS.md`. A different machine can give different runtimes.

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

## Local browser viewer

Start the local server from the project root:

```bash
python -m workcellfit.web
```

Then open `http://127.0.0.1:8000/` in a browser. Use `--port` to change the
port and `--open` to open the browser automatically:

```bash
python -m workcellfit.web --host 127.0.0.1 --port 8000 --open
```

**Current viewer scope.** The browser page accepts one seam, one base pose or
a base grid, and one table box for optional collision checking. The engine
supports YAML scenario loading and welding process constraints, but these are
not yet integrated into the browser interface:

- The viewer cannot load a YAML scenario file; values are typed into the form.
- The viewer does not send or apply a `process:` block. Welding orientation
  constraints and `orientation_failure` results are available only through
the CLI and its JSON/CSV exports.
- Robustness and dense-validation results are not shown in the viewer.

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
- **Dense continuity.** Up to `validation.max_placements` feasible placements
  are checked again on a seam with `dense_factor - 1` extra waypoints per
  segment. The report gives the number of tested placements and the factor; it
  does not cover the other placements or other spacings. It also reports how
  far the tool strays from the straight chord between two dense waypoints while
  the joints interpolate. A large value means the waypoint spacing is too coarse
  for a process that must keep the tool on the seam.
- **Robustness.** The base and part poses move by uniform offsets, and the
  whole path check runs again. When a `collision` block is present, every trial
  also runs the sampled collision check; `robustness.collision: false` keeps a
  kinematic-only comparison. Each failed trial is put in one category
  (`kinematic_failure`, `joint_limit_failure`, `path_discontinuity`,
  `orientation_failure`, `collision_failure`, `evaluation_error`) by its first
  blocking reason. The
  report gives the observed success rate, the category counts and a 95% Wilson
  interval. The interval assumes independent trials, so it is approximate;
  the threshold is an acceptance rule, not a guarantee. The JSON and CSV
  exports state whether collision was enabled and include the collision
  configuration and sampling settings.

Limits that matter:

- Collision is sampled at the stated settings, and the geometry is simplified. A "feasible" path can still pass through a fixture that a sample or a hull misses. A scenario without a `collision` block does not check collision at all.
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
- The DH cross-check in the tests uses numbers from the same URDF data. There
  is no third-party oracle yet (`roboticstoolbox-python` is an optional extra).
- The web viewer covers only part of the engine (see "Local browser viewer").

## Validation results

Measured numbers, settings and the commands to repeat them are in
`BENCHMARKS.md`.

| Check | Result |
| --- | --- |
| Local check (`python scripts/check.py`) | Compile, ruff, tests and all eight scenario files parse; 225 passed, 1 skipped (the optional Python-FCL test, because `python-fcl` is not installed) |
| Convex distance against analytic formulas | 37 deterministic cases match the closed form within numerical round-off |
| GJK against Python-FCL 0.7.0.11 | 82 pairs; 78 agree on the label; the 4 differences are exact-touch contact; 0 false negatives; maximum clearance error 5.6e-17 m |
| Collision-enabled robustness (`robust_collision_demo.yaml`, 100 trials, seed 20261216) | Kinematic only: 100/100; with collision: 61/100, with 39 `collision_failure` trials |
| Welding constraints (`welding_seam.yaml`, `welding_orientation_failure.yaml`) | 2 of 3 and 1 of 2 base candidates feasible; the others fail with reason `orientation` |
| Adaptive sampling demo (`scripts/path_collision_demo.py`) | Uniform 0.100 rad misses the collision; adaptive 0.100 rad and uniform 0.050 rad find it |

These results come from one machine, one robot (UR10e) and synthetic
scenarios. They are evidence for this implementation, not a guarantee for a
real cell.

## Checks

```bash
python -m pytest
python scripts/check.py

# optional independent collision check, in a separate environment
python -m pip install ".[validation]"
python scripts/collision_validation.py
```

`scripts/check.py` compiles the sources, runs `ruff` when it is installed,
runs the tests, runs the collision cross-check when python-fcl is present, and
parses every file in `scenarios/`. It returns 0 only when every step passes.
Results are in `BENCHMARKS.md` section 5.

Compare kinematic-only and collision-enabled robustness on the same samples:

```bash
python scripts/robustness_collision_compare.py scenarios/robust_collision_demo.yaml \
    --json results/robust_collision_experiment.json
```

The result is in `BENCHMARKS.md` section 6. `scenarios/robust_collision_demo.yaml`
is the example where a placement is kinematically robust but loses feasibility
when collision is enabled; its grid shows the same colour labels in the
viewer and in the JSON/CSV reports.

The suite covers transforms, forward kinematics against a closed-form planar
arm, the Jacobian against finite differences, IK round trips, UR10e link
lengths and reach, scenario parsing, path continuity, robustness, dense
validation and the example scenarios.

## Technologies

- Python 3.11, NumPy and SciPy for numerics, PyYAML for scenario files.
- Own forward kinematics, geometric Jacobian, damped-least-squares IK, GJK
  distance and path-continuous IK over a layered graph. No robotics or
  collision library is used at runtime.
- Standard-library HTTP server and plain HTML, CSS and JavaScript for the
  local viewer. No front-end framework and no build step.
- pytest and ruff for development; GitHub Actions CI on Ubuntu and Windows
  (`.github/workflows/ci.yml`).
- Optional extras: `python-fcl` for independent collision cross-checks,
  `roboticstoolbox-python` as a test oracle (not installed), `matplotlib`
  (no module imports it yet), `pybullet` (not used).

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
  cli.py        command line
  export.py     JSON and CSV
  web/          frozen local viewer
scenarios/      reproducible example scenarios
data/robots/    UR10e description and provenance
scripts/        check and measurement scripts
tests/          unit and end-to-end tests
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
