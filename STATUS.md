# Feature status

One row per feature. States: **implemented**, **partially implemented**,
**unimplemented**, **unverified**, **blocked**. The rule for each state is in
`AGENTS.md`.

"Test" names the test file. "Example" names a scenario or command that shows
the feature. A limit is stated whenever a feature can be over-read.

## Implemented

| Feature | Module | Test | Example | Limit |
| --- | --- | --- | --- | --- |
| SE(3) transforms, rotation helpers | `transform.py` | `test_transforms.py` | engine use | — |
| Forward kinematics | `kinematics/fk.py` | `test_fk_jacobian.py` | engine use | — |
| Geometric Jacobian | `kinematics/jacobian.py` | `test_fk_jacobian.py` | engine use | — |
| Yoshikawa manipulability | `kinematics/manipulability.py` | `test_fk_jacobian.py` | `--out` JSON | reported, never a gate |
| Numerical inverse kinematics | `kinematics/ik.py` | `test_ik.py` | engine use | damped least squares, not analytic |
| URDF and XACRO loading | `robots/` | `test_urdf.py`, `test_xacro.py` | every run | one robot only |
| UR10e model and datasheet check | `robots/catalog.py` | `test_ur10e.py` | every run | DH check uses the same URDF data |
| Per-waypoint feasibility, joint margin | `placement/feasibility.py` | `test_placement.py` | `straight_seam.yaml` | reach and limits only |
| Base-pose grid search | `placement/grid.py` | `test_placement.py` | `straight_seam.yaml` | exhaustive grid, no optimizer |
| Path-continuous IK | `pathik.py` | `test_pathik.py` | `path_seam.yaml` | sampled spin grid |
| Scenario parsing | `scenario.py` | `test_scenario.py` | `scenarios/*.yaml` | unknown keys are rejected |
| CLI, JSON and CSV export | `cli.py`, `export.py` | `test_cli.py`, `test_examples.py` | all scenarios | — |
| Free-spin sensitivity measurement | `scripts/spin_sensitivity.py` | not a test | script run | numbers are machine-specific |

## Partially implemented

| Feature | Module | Test | Example | Limit |
| --- | --- | --- | --- | --- |
| Monte Carlo robustness and Wilson interval | `robustness.py` | `test_robustness.py` | `robust_path_seam.yaml`, `robust_compare.yaml` | kinematic only; base and part pose move; no collision; interval is approximate |
| Dense continuity check and tool deviation | `validation.py` | `test_validation.py` | `path_seam.yaml` | a pass is evidence at one spacing, not a proof; capped placements |
| 3D viewer | `web/` | none | `python -m workcellfit.web` | frozen; one state unverified |

## Unverified

| Feature | Module | Why unverified | What would verify it |
| --- | --- | --- | --- |
| FK/IK against an independent implementation | `kinematics/` | `roboticstoolbox-python` is not installed | run the `oracle` extra and compare poses |
| Viewer state reset after a failed run | `web/static/app.js` | reviewed, not tested | a browser test of two runs in a row |
| CI workflow | `.github/workflows/ci.yml` | the repository has no remote | first run on GitHub |

## Unimplemented

| Feature | Notes |
| --- | --- |
| Collision checking | blocked, see below |
| Work-angle and travel-angle cone | the torch axis is fixed per seam |
| Reachability map pre-filter | grid search only |
| Placement optimizer (CMA-ES, PSO) | no optimizer package, none written |
| Second robot | UR10e only |
| Failure explanations and suggested fixes | per-point reasons exist, no advice |
| Benchmark suite (10 to 20 scenarios) | four example scenarios exist |
| Tolerated-error radius | the interval is reported, not a radius |
| Cycle time, dynamics, safety | out of scope |

## Blocked

| Feature | Reason | Decision |
| --- | --- | --- |
| Collision checking | PyBullet has no wheel for the development machine and needs a C++ toolchain | `PROJECT.md` 16.4; no replacement library is approved |

## Environment used for the numbers in the docs

Measured on the development machine, December 2026:

| Item | Value |
| --- | --- |
| OS | Windows, Git Bash |
| Python | 3.11.9 |
| numpy | 2.4.6 |
| scipy | 1.17.1 |
| PyYAML | 6.0.4 |
| pytest | 9.2.0 |
| matplotlib | 3.11.2 (not imported by the engine) |

The test count and the example output in `README.md` belong to this
environment. A different machine can give different runtimes, and the number
of IK restarts can change an individual result.
