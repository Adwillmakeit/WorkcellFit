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
| UR10e model and datasheet check | `robots/catalog.py` | `test_ur10e.py` | every run | DH check uses the same URDF data; independent Robotics Toolbox cross-check in `docs/FK_IK_VALIDATION.md` |
| Forward kinematics against independent oracle | `kinematics/crosscheck.py` | `test_kinematics_oracle.py` (skips without Robotic Toolbox) | `scripts/kinematics_validation.py` | validation-only extra; 746 UR10e configurations, finite sample |
| Geometric Jacobian against independent finite differences | `kinematics/crosscheck.py` | `test_kinematics_oracle.py` (skips without Robotic Toolbox) | `scripts/kinematics_validation.py` | 58 UR10e configurations; finite-difference reference, not analytic proof |
| Inverse kinematics against independently generated targets | `kinematics/crosscheck.py` | `test_kinematics_oracle.py` (skips without Robotic Toolbox) | `scripts/kinematics_validation.py` | numeric solver; 83/86 reachable targets at defaults; 3 near-singular failed searches; unreachability only proven outside the reach bound |
| Collision screening (convex hulls, boxes) | `collision/` | `test_collision.py` | `collision_seam.yaml` | conservative hulls; simplified boxes; not industrially validated |
| Convex distance against analytic formulas | `collision/gjk.py` | `test_collision_ground_truth.py` | 37 deterministic cases | only boxes, tetrahedron and octahedron cases with a closed form; not the mesh hulls |
| GJK cross-check against Python-FCL | `collision/crosscheck.py` | `test_collision_fcl.py` (skips without FCL) | `scripts/collision_validation.py`, `docs/COLLISION_VALIDATION.md` | validation-only extra; same hulls in both engines, so it checks arithmetic, not geometry |
| Sampled path collision, uniform or adaptive | `collision/scene.py` | `test_collision.py` | `collision_seam.yaml`, `scripts/path_collision_demo.py` | sampled, not continuous; `max_samples` can make the step coarser than `resolution`; base pose now places the robot in the world frame |
| Shared outcome labels for grid and export | `placement/outcome.py` | `test_collision.py` | grid and JSON/CSV | four labels only; a mixed failure is labelled by the stated reason |
| Per-waypoint feasibility, joint margin | `placement/feasibility.py` | `test_placement.py` | `straight_seam.yaml` | reach and limits only |
| Collision on the move between waypoints | `placement/feasibility.py` | `test_collision.py` | page and `collision_seam.yaml` | one collision checker call per solved segment; sampled |
| Base-pose grid search | `placement/grid.py` | `test_placement.py` | `straight_seam.yaml` | exhaustive grid, no optimizer |
| Path-continuous IK | `pathik.py` | `test_pathik.py` | `path_seam.yaml` | sampled spin grid |
| Welding work-angle and travel-angle constraints | `processes/base.py`, `processes/welding.py`, `tasks/seam.py` | `test_process_welding.py` | `welding_seam.yaml`, `welding_orientation_failure.yaml` | sampled angular grid; fixed tool/TCP convention; no stand-off check; not industrial welding validation |
| Scenario parsing | `scenario.py` | `test_scenario.py` | `scenarios/*.yaml` | unknown keys are rejected |
| CLI, JSON and CSV export | `cli.py`, `export.py` | `test_cli.py`, `test_examples.py` | all scenarios | — |
| Browser application: scenario selector, parsed configuration, single placement check, live grid, cell inspect, plan view | `web/scenarios.py`, `web/service.py`, `web/server.py`, `web/static/` | `test_web.py`, browser verification | `python -m workcellfit.web`, `docs/screenshots/v1/` | approved bundled scenarios only; no YAML upload or custom seam; legacy typed endpoints kept for compatibility |
| Browser robustness, dense validation and over-limit handling | `web/service.py`, `web/server.py` | `test_web.py` | robustness and dense buttons on `robust_collision_demo.yaml`, `path_seam.yaml` | limits enforced; trial counts never silently reduced; no estimated completion percentage |
| Deployment support: `PORT`/host env, `/api/health`, request limits, Render blueprint, Dockerfile | `web/server.py`, `web/scenarios.py`, `render.yaml`, `Dockerfile`, `DEPLOYMENT.md` | `test_web.py` HTTP tests | `DEPLOYMENT.md` | prepared and checked locally; not publicly deployed; Docker build not tested on this machine |
| Free-spin sensitivity measurement | `scripts/spin_sensitivity.py` | not a test | script run | numbers are machine-specific |
| Monte Carlo robustness, failure categories and Wilson interval | `robustness.py` | `test_robustness.py` | `robust_path_seam.yaml`, `robust_compare.yaml`, `robust_collision_demo.yaml`, `scripts/robustness_collision_compare.py` | sampled path check; optional sampled collision per trial; kinematic-only mode kept with `robustness.collision: false`; base and part pose move; process orientation failure is reported as `orientation_failure`; interval is approximate; pass rate is observed, not a reliability guarantee |
| Dense continuity check and tool deviation | `validation.py` | `test_validation.py` | `path_seam.yaml` | a pass is evidence at one spacing, not a proof; capped placements |

## Partially implemented

| Feature | Module | Test | Example | Limit |
| --- | --- | --- | --- | --- |
| Legacy typed-form endpoints (`/api/evaluate`, `/api/search`) | `web/server.py` | `test_web.py` | compatibility only | the page now uses the scenario API; the legacy path does not include process, robustness or dense checks |

## Welding constraint evidence

Commit `cab77ae` adds the process interface and welding constraints. The
welding process constraint is implemented in `processes/welding.py`. It
is connected to the core engine only through `processes/base.py`. The seam
provides the travel tangent, outward surface normal and TCP frame; the welding
constraint supplies sampled acceptable tool `+Z` axes and checks the actual
tool axis from forward kinematics at every waypoint.

| Check | Result |
| --- | --- |
| Analytic tests in `tests/test_process_welding.py` | Work angle, travel angle, combined formula, normal projection, rigid part-pose transform, reversed seam, tolerance boundaries, valid and invalid tool axes |
| Example with nominal angles | `welding_seam.yaml`: 3 candidates, 2 feasible, 1 `orientation_failure` at x = 0.3 m |
| Example with explicit desired axis | `welding_orientation_failure.yaml`: 2 candidates, 1 feasible, 1 `orientation_failure` at x = 0.45 m |
| Core integration | Grid, path, dense validation and robustness use the same process validator; failure reason is `orientation` and robustness category is `orientation_failure` |
| Export | JSON includes the process configuration, conventions and checked/not-checked lists; CSV includes process columns |

Known limits: angular tolerances are sampled on a finite grid, not continuous;
the torch is treated as rotationally symmetric; only orientation is gated (no
stand-off, torch geometry, heat input or weld quality); examples use synthetic
geometry, one robot and one machine; this is **not** industrial welding
validation. The conventions and equations are in `PROJECT.md` section 16.15.

## Collision-enabled robustness evidence

Commit `c81eac5` adds collision to robustness trials and compares
kinematic-only and collision-enabled runs on the same placements, ranges and
seed (`scripts/robustness_collision_compare.py`).

| Measure | Kinematic only | Kinematic + collision |
| --- | ---: | ---: |
| Scenario | `robust_collision_demo.yaml` | `robust_collision_demo.yaml` |
| Trials, seed 20261216 | 100 | 100 |
| Successes | 100 (100.0%) | 61 (61.0%) |
| Additional failures caused by collision | — | 39 (39.0%) |
| Failure categories | all zero | 39 `collision_failure`; other four zero |
| Collision samples evaluated | 0 | 2079 (1530 refined) |
| Runtime | 19.915 s | 314.482 s (15.79x) |

`scenarios/robust_collision_demo.yaml` is the example: the nominal grid shows
x = -0.2 and x = -0.1 m as `collision_failure` (red) and x = 0.0 m as
`feasible` (green). At x = 0.0 m the placement is kinematically robust
(100/100) but loses feasibility with collision enabled (61/100). The existing
coloured grid and the JSON/CSV reports use the same outcome labels; collision
configuration, sampling settings and enabled/disabled state are exported.

Known limitations: collision is sampled, not continuous; robot links are
convex hulls and the fixture is a box; 100 trials, one placement and one seed
give an approximate interval and no guarantee of real-world reliability; the
runtime ratio is specific to this near-boundary fixture and adaptive settings.
Details and the full method are in `BENCHMARKS.md` section 6.

## v1 browser application evidence

Measured on the development machine, December 2026, with Edge headless
(1440 px and 420 px viewports) driving the real page through the browser
debugging protocol. The helper scripts stayed outside Git. No JavaScript
exception was reported by the page during the run.

| Check | Result |
| --- | --- |
| `welding_seam.yaml` grid | 2 of 3 bases feasible; 1 orientation failure at x = 300 mm; path and welding orientation checked, collision not checked |
| `welding_seam.yaml` feasible base x = 0, y = 0 | Feasible; kinematics, joint limits, path continuity and process orientation passed; collision not checked; robustness not evaluated |
| `welding_seam.yaml` orientation failure, base x = 300, y = 0 | Kinematics and joint limits passed; process orientation failed at waypoint 1; path continuity not checked; collision not checked; robustness not evaluated |
| `collision_seam.yaml` grid and inspect | 1 of 1 feasible; collision passed with 9 state samples and 20.7 mm closest clearance; process orientation not applicable; path continuity passed |
| `welding_orientation_failure.yaml` grid and inspect | 1 of 2 feasible; x = 450 mm failed process orientation at waypoint 1 |
| `robust_collision_demo.yaml` grid | 1 of 3 feasible; 2 collision failures; x = 0 feasible; collision checked, process orientation not applicable |
| `robust_collision_demo.yaml` robustness from the page, 20 trials, seed 20261216, collision on | 1 placement tested; 13 of 20 successful (65.0 %); 95 % Wilson interval 43.3 % to 81.9 %; 7 `collision_failure` (35.0 %), other categories 0; 477 collision samples (360 refined); verdict fail against 95 %; collision enabled yes, process enabled no; ranges and seed shown; runtime 59.24 s in the 18 December 2026 capture (71.5 s in an earlier capture under parallel load) |
| Cell detail after robustness | Base x = 0, y = 0 now shows robustness failed, while still feasible for the nominal path |
| `path_seam.yaml` dense check from the page | 1 of 1 feasible placement tested, dense factor 4, 3 to 9 waypoints, verdict pass, max joint step 2.86°, tool deviation 0.209 mm / 0.000° |
| Error handling | Empty base x shows `"x" needs a number`; 1000 trials shows a clear limit error; server rejects body over 32 KiB with HTTP 413 and bad JSON with HTTP 400 |
| Narrow layout | 420 px viewport: `scrollWidth` 420, overflow 0; result card width 392 px |
| Scenario switching | Selector reloads configuration, base defaults, robustness/dense controls and clears old results |
| CLI parity | All four key scenario grids match the CLI export candidate by candidate (3 + 2 + 1 + 3 candidates); the full 100-trial robustness run is compared in `BENCHMARKS.md` section 11 |
| Clean-clone install | A new local clone of `feature/v1-product`, a new virtual environment and `pip install -e ".[dev]"` installed cleanly; the CLI exited 0 on `welding_orientation_failure.yaml`; the web server returned health `status: ok` with 8 scenarios and HTTP 200 for the page and `/api/scenarios` |

Screenshots are in `docs/screenshots/v1/`. Screenshots 01 to 06 were
re-captured on 18 December 2026 from the real page at commit `474d228`:

- `01-welding-grid.png`: scenario setup, plan view, grid and feasible bases.
- `02-orientation-failure.png`: placement result and orientation failure explanation.
- `03-collision-seam.png`: collision passed with sample count and clearance.
- `04-robustness.png`: robustness totals, interval, failure categories and ranges.
- `05-dense-validation.png`: dense continuity result.
- `06-narrow-viewport.png`: 420 px layout.
- `07-fk-ik-validation.png`: evidence figure drawn from `results/kinematics_validation.json` (not a browser screenshot).

CLI parity is checked by running the CLI with `--out` and comparing the
JSON records with the API grid stream and robustness endpoint (same seed,
same scenario). Results are recorded in `BENCHMARKS.md` section 11. Grid
comparisons covered `welding_seam.yaml`, `welding_orientation_failure.yaml`,
`collision_seam.yaml` and `robust_collision_demo.yaml`.

## CI workflow evidence

GitHub Actions run 50117044099 on `master` at commit `3841f66` completed with
conclusion **success** (Ubuntu and Windows, Python 3.11). The repository now
has a remote at `https://github.com/Adwillmakeit/WorkcellFit`. The v1 product,
independent validation and documentation refresh were later integrated into
`master` and pushed; the same project check passed locally before the push
(250 passed, 2 optional tests skipped).

## Collision validation evidence

The full method, commands and scope limits are in
`docs/COLLISION_VALIDATION.md`. Three kinds of evidence exist. They are not
interchangeable.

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

## FK/IK validation evidence

Reference: `roboticstoolbox-python` 1.5.0 (spatialmath 1.1.19, xacrodoc
2.0.2) in a separate environment (Python 3.13.5). The reference expands the
pinned UR10e xacro independently and loads it with its own URDF parser and FK.
The project environment does not need the oracle. The full method, commands
and limitations are in `docs/FK_IK_VALIDATION.md`; measurements are in
`BENCHMARKS.md` section 12, and the evidence figure is
`docs/screenshots/v1/07-fk-ik-validation.png`.

| Part | Result |
| --- | --- |
| FK, 746 configurations, seed 20261218 | Max position error 5.579e-16 m; max orientation error 3.721e-16 rad; mean 9.483e-17 m / 1.042e-16 rad; no increase near joint limits or with TCP/base frames |
| Jacobian, 58 configurations | Max linear error 3.281e-10; max angular error 2.039e-10; step study shows expected truncation/round-off trade-off; TCP and base-frame conventions agree |
| IK, 86 reachable reference targets | 83 success (96.5%); all 83 inside limits and confirmed by reference FK; max residual 9.954e-7 m / 9.934e-7 rad |
| IK, 3 unreachable targets | All failed; all proven unreachable by the triangle-inequality bound 1.6272927823831849 m |
| IK failures | 3 near-singular targets failed at default 10 restarts; 2 solved with 20 restarts; all 3 solved from the generating configuration |
| Seed study, one restart, 20 targets | centre 19/20; generating q 20/20; two random starts 12/20 each |
| Report checks | All 8 checks passed; script exit code 0; no engine code changed; no tolerance loosened |

## Unverified

| Feature | Module | Why unverified | What would verify it |
| --- | --- | --- | --- |
| Industrial welding validation | `processes/welding.py` | no welding procedure, real cell data or third-party weld planner was used | compare orientation results with a validated offline programming tool and a qualified welding procedure |
| Docker image build and run | `Dockerfile` | Docker is not installed on the development machine | `docker build` and `docker run` on a host with Docker |
| Public deployment | `render.yaml`, `DEPLOYMENT.md` | no hosting account was connected | apply the Render Blueprint, open `/api/health` and the page on the public URL |

## Unimplemented

| Feature | Notes |
| --- | --- |
| Continuous collision guarantee | all methods are sampled; none has a sweep or interval proof |
| Continuous orientation guarantee | process tolerances are sampled on a finite angular grid |
| Painting, drilling and cutting constraints | only the small process interface is documented; welding is the only implemented process |
| Stand-off distance constraint | seam positions are checked, but only tool orientation is gated today |
| Reachability map pre-filter | grid search only |
| Placement optimizer (CMA-ES, PSO) | no optimizer package, none written |
| Second robot | UR10e only |
| Suggested fixes for a failure | reasons, pairs and sample locations exist; no advice |
| Clearance and robustness overlays on the grid | the grid colours by outcome and manipulability; clearance is reported per candidate but not painted; robustness results are shown in the robustness card and attached to cell inspection, but are not a grid colour |
| Larger benchmark suite (10 to 20 scenarios) | eight example scenarios and the measured records in `BENCHMARKS.md` |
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
| Validation oracle (separate environment, not runtime) | roboticstoolbox-python 1.5.0, spatialmath 1.1.19, xacrodoc 2.0.2, Python 3.13.5, numpy 2.5.5, scipy 1.18.1, PyYAML 6.0.5 |

The test count and the example output in `README.md` belong to this
environment. A different machine can give different runtimes, and the number
of IK restarts can change an individual result.
