# Feature status

One row per feature. States: **implemented**, **partially implemented**,
**unimplemented**, **unverified**, **blocked**. The rule for each state is in
`AGENTS.md`.

"Test" names the test file. "Example" names a scenario or command that shows
the feature. A limit is stated whenever a feature can be over-read. Measured
numbers, runtimes and the manual browser observations are in `BENCHMARKS.md`.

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
| Collision screening (convex hulls, boxes) | `collision/` | `test_collision.py` | `collision_seam.yaml` | conservative hulls; simplified boxes; not industrially validated |
| Convex distance against analytic formulas | `collision/gjk.py` | `test_collision_ground_truth.py` | 37 deterministic cases | only boxes, tetrahedron and octahedron cases with a closed form; not the mesh hulls |
| GJK cross-check against Python-FCL | `collision/crosscheck.py` | `test_collision_fcl.py` (skips without FCL) | `scripts/collision_validation.py` | validation-only extra; same hulls in both engines, so it checks arithmetic, not geometry |
| Sampled path collision, uniform or adaptive | `collision/scene.py` | `test_collision.py` | `collision_seam.yaml`, `scripts/path_collision_demo.py` | sampled, not continuous; `max_samples` can make the step coarser than `resolution` |
| Shared outcome labels for grid and export | `placement/outcome.py` | `test_collision.py` | grid and JSON/CSV | four labels only; a mixed failure is labelled by the stated reason |
| Per-waypoint feasibility, joint margin | `placement/feasibility.py` | `test_placement.py` | `straight_seam.yaml` | reach and limits only |
| Collision on the move between waypoints | `placement/feasibility.py` | `test_collision.py` | page and `collision_seam.yaml` | one collision checker call per solved segment; sampled |
| Base-pose grid search | `placement/grid.py` | `test_placement.py` | `straight_seam.yaml` | exhaustive grid, no optimizer |
| Path-continuous IK | `pathik.py` | `test_pathik.py` | `path_seam.yaml` | sampled spin grid |
| Scenario parsing | `scenario.py` | `test_scenario.py` | `scenarios/*.yaml` | unknown keys are rejected |
| CLI, JSON and CSV export | `cli.py`, `export.py` | `test_cli.py`, `test_examples.py` | all scenarios | — |
| Free-spin sensitivity measurement | `scripts/spin_sensitivity.py` | not a test | script run | numbers are machine-specific |

## Partially implemented

| Feature | Module | Test | Example | Limit |
| --- | --- | --- | --- | --- |
| Monte Carlo robustness and Wilson interval | `robustness.py` | `test_robustness.py` | `robust_path_seam.yaml`, `robust_compare.yaml` | kinematic only; base and part pose move; collision not tested in the examples; interval is approximate |
| Dense continuity check and tool deviation | `validation.py` | `test_validation.py` | `path_seam.yaml` | a pass is evidence at one spacing, not a proof; capped placements |
| Live base grid, cell details, sampling line | `web/` | none | `python -m workcellfit.web` | grid and collision detail observed in a browser (see `BENCHMARKS.md`); state reset after a failed run still untested; only manipulability is an overlay |

## Collision validation evidence

Three kinds of evidence exist. They are not interchangeable.

**Analytically validated.** The expected value comes from a formula or a
direct vertex calculation in the test itself. 37 cases in
`tests/test_collision_ground_truth.py`:

| Case | Result |
| --- | --- |
| Separated axis-aligned boxes, 1 to 3 axes | distance matches the axis-gap formula; error below 1e-12 m |
| Overlapping and exactly touching boxes | 0.0; touching labelled a collision |
| Clearances 1e-2 to 1e-8 m | the gap, within 1e-10 m |
| Gap of 1e-10 m | reads 0; numerical floor near 1e-9 m |
| Rotated cube, rotated tetrahedron, octahedron | distance matches the closed form for that pose |
| Translation by 1 m and 1000 m | distance unchanged |

**Independently cross-checked.** The expected value comes from another
implementation, Python-FCL 0.7.0.11, given the same hulls and the same world
poses. 82 pairs, 3 fixed seeds:

| Case | Result |
| --- | --- |
| Separated, near-contact, overlapping, translated boxes | labels agree, distances agree to float64 round-off |
| Rotated boxes and random convex hulls | 16 of 16 agree in every seed |
| UR10e link hulls against box fixtures | 12 of 12 agree in every seed |
| Exact touching | labels differ by design; both distances are 0.0 m |
| False negatives | none in any seed |
| Unresolved disagreements | none |

**Not validated.** Neither of the above checks these:

- The convex hull as a model of the real link. Both engines use the same hull.
- The URDF link frames, mesh origins and the forward kinematics.
- What happens between two sampled joint states on a path.
- Contact with real CAD meshes, friction, deformation or safety margins.

## Unverified

| Feature | Module | Why unverified | What would verify it |
| --- | --- | --- | --- |
| FK/IK against an independent implementation | `kinematics/` | `roboticstoolbox-python` is not installed | run the `oracle` extra and compare poses |
| Viewer state reset after a failed run | `web/static/app.js` | reviewed, not tested | a browser test of two runs in a row |
| CI workflow | `.github/workflows/ci.yml` | the repository has no remote | first run on GitHub |

## Unimplemented

| Feature | Notes |
| --- | --- |
| Continuous collision guarantee | all methods are sampled; none has a sweep or interval proof |
| Work-angle and travel-angle cone | the torch axis is fixed per seam |
| Reachability map pre-filter | grid search only |
| Placement optimizer (CMA-ES, PSO) | no optimizer package, none written |
| Second robot | UR10e only |
| Suggested fixes for a failure | reasons, pairs and sample locations exist; no advice |
| Clearance and robustness overlays on the grid | the grid colours by outcome and manipulability; clearance is reported per candidate but not painted; robustness is not sent to the page |
| Larger benchmark suite (10 to 20 scenarios) | five example scenarios and a five-row record exist in `BENCHMARKS.md` |
| Tolerated-error radius | the interval is reported, not a radius |
| Cycle time, dynamics, safety | out of scope |

## Blocked

| Feature | Reason | Decision |
| --- | --- | --- |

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
