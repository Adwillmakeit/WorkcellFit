# WorkcellFit

WorkcellFit is a small Python engine that answers one question for a fixed
welding robot: **where can the base be mounted so that a whole seam is
reachable in one continuous motion?**

It searches a grid of base poses (x, y, z, yaw), solves inverse kinematics for
each seam waypoint, builds a layered graph of the IK solutions, and keeps only
the base poses that pass every waypoint without a large joint jump between
them. It also moves the base and part a little, re-runs the check, and reports
how often the placement still works.

The tool is a **screening aid**. It uses kinematics only. It does not check
collisions, work angles, cycle time or safety.

## Status

| Area | State |
| --- | --- |
| Forward kinematics, Jacobian, numerical IK (own code, NumPy/SciPy) | Done |
| UR10e model from the ROS-Industrial description package | Done |
| Per-waypoint feasibility, joint-limit margin, manipulability | Done |
| Path-continuous IK (layered graph + dynamic programming) | Done |
| Dense continuity re-check and tool-deviation report | Done |
| Monte Carlo robustness with a 95% interval | Preliminary, kinematic only |
| Collision checking | Not implemented |
| Work-angle / travel-angle cone | Not implemented |
| Second robot, optimizer, reachability map | Not implemented |

Collision checking is deferred: PyBullet has no wheel for the development
machine (see `PROJECT.md` 16.4). Every exported result says that collision is
not checked.

## Quick start

Python 3.11 and the packages in `pyproject.toml` (`numpy`, `scipy`, `pytest`,
`pyyaml`, `matplotlib`) are enough.

```bash
python -m venv .venv
./.venv/Scripts/activate        # Windows; use source .venv/bin/activate elsewhere
pip install -e .

python -m workcellfit scenarios/path_seam.yaml --out results
python -m pytest
```

The last command writes `results/path_seam.json`, `results/path_seam.csv` and
`results/path_seam_dense.csv`.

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

## What is checked, and how well

- **Reach and joint limits.** A waypoint passes when one sampled torch frame has
  an IK solution inside the joint limits, with a 5% margin by default.
- **Path continuity.** A placement passes only when every waypoint connects to
  the next without a joint jump larger than `max_joint_jump_deg`.
- **Dense continuity.** Up to `validation.max_placements` feasible placements
  are checked again on a seam with `dense_factor - 1` extra waypoints per
  segment. The report gives the number of tested placements and the factor; it
  does not cover the other placements or other spacings. It also reports how
  far the tool strays from the straight chord between two dense waypoints while
  the joints interpolate. A large value means the waypoint spacing is too coarse
  for a process that must keep the tool on the seam.
- **Robustness.** The base and part poses move by uniform offsets, and the
  whole path check runs again. The report gives the observed success rate and a
  95% Wilson interval. The interval assumes independent trials, so it is
  approximate; the threshold is an acceptance rule, not a guarantee.

Limits that matter:

- Collision is not checked, so a "feasible" path can pass through a fixture.
- The free spin of the torch is sampled on a finite grid. A missing path means
  "no path at this spin resolution", not "no physical path".
- IK is numerical (damped least squares with restarts). A failure means no
  solution was found, not that none exists.
- The dense check is sampled too. It reduces the chance of a missed
  discontinuity; it does not prove that none exists.
- The DH cross-check in the tests uses numbers from the same URDF data. There
  is no third-party oracle yet (`roboticstoolbox-python` is an optional extra).

## Tests

```bash
python -m pytest
```

The suite covers transforms, forward kinematics against a closed-form planar
arm, the Jacobian against finite differences, IK round trips, UR10e link
lengths and reach, scenario parsing, path continuity, robustness and dense
validation.

## Layout

```
workcellfit/
  kinematics/   forward kinematics, Jacobian, DLS inverse kinematics
  placement/    per-waypoint feasibility, base grid
  tasks/        seam and free-spin sampling
  pathik.py     layered graph + dynamic programming
  validation.py dense re-check and tool deviation
  robustness.py Monte Carlo re-check and interval
  export.py     JSON and CSV
  web/          frozen local viewer
scenarios/      example scenario files
data/robots/    UR10e description and provenance
tests/          unit and end-to-end tests
```

## Background

The design and the locked decisions are in `PROJECT.md`. Weaknesses, planned
work and validation goals are in that file, sections 9 and 16. This project does
not claim a new base-placement method; reachability maps and base placement are
well studied. The contribution is an open, explainable, tested implementation
with stated limits.
