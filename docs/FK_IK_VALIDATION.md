# Independent forward and inverse kinematics validation

This report records an independent comparison of WorkcellFit's forward
kinematics (FK), geometric Jacobian and inverse kinematics (IK) against
Robotics Toolbox for Python. It is a validation record, not part of the
runtime engine.

**Result in one sentence.** On the tested UR10e configurations, WorkcellFit
FK and Jacobian agree with the independent reference to numerical precision;
WorkcellFit IK reaches 83 of 86 independently generated reachable targets with
the default solver settings, with every successful solution checked by the
reference FK and inside the joint limits. Three near-singular targets were not
solved within the default restart budget; these are failed searches, not
wrong poses.

FK, Jacobian and IK are reported separately below. A pass in one part is not a
statement about another part.

![FK, Jacobian and IK validation evidence](screenshots/v1/07-fk-ik-validation.png)

*Figure 1. Validation evidence drawn from `results/kinematics_validation.json`
(seed 20261218): worst observed error against the acceptance limit, and IK
outcomes for the 89 generated targets.*

## 1. Reference library and environment

| Item | Value |
| --- | --- |
| Reference library | `roboticstoolbox-python` **1.5.0** |
| Spatial maths | `spatialmath-python` 1.1.19 |
| Xacro expander for the reference | `xacrodoc` 2.0.2 |
| Reference environment | separate virtual environment, Python 3.13.5, numpy 2.5.5, scipy 1.18.1, PyYAML 6.0.5 |
| WorkcellFit project environment | Python 3.11.9, numpy 2.4.6, scipy 1.17.1, PyYAML 6.0.4 |
| Engine dependency change | none; the oracle stays an optional extra and is never imported by engine modules |

The `oracle` extra already existed in `pyproject.toml`. The package was
installed only in the separate environment:

```bash
python -m venv "$LOCALAPPDATA/Temp/wcf-rtb-venv"
"$LOCALAPPDATA/Temp/wcf-rtb-venv/Scripts/python" -m pip install \
    roboticstoolbox-python scipy pyyaml pytest
PYTHONPATH=. "$LOCALAPPDATA/Temp/wcf-rtb-venv/Scripts/python" \
    scripts/kinematics_validation.py --json results/kinematics_validation.json
```

The normal test environment runs without the oracle; the optional comparison
tests are skipped there. The comparison tests run with:

```bash
PYTHONPATH=. "$LOCALAPPDATA/Temp/wcf-rtb-venv/Scripts/python" -m pytest \
    tests/test_kinematics_oracle.py tests/test_kinematics_validation.py
```

No reference FK code was copied from WorkcellFit. The reference chain is
built independently:

1. `xacrodoc` expands the pinned UR10e xacro files. WorkcellFit uses its own
   xacro expander.
2. Visual, collision and inertial elements are removed from the expanded URDF
   because the visual meshes are not stored in this repository and have no
   effect on the kinematic chain. Joints, links, origins, axes and limits are
   unchanged.
3. Robotics Toolbox loads that URDF with its own parser and computes FK and
   its own forward kinematics.
4. WorkcellFit loads the same pinned xacro source through its own expander
   and parser.

The joint limits from the two loaders agree exactly: maximum difference
`0.0` rad over all six joints.

## 2. Robot model and frame assumptions

| Item | Value |
| --- | --- |
| Robot | UR10e |
| Source | `UniversalRobots/Universal_Robots_ROS2_Description`, commit `85d2ad8d1526ee6c0f21dca94e1e697c83706b71`, pinned under `data/robots/ur10e` |
| Base link | `base_link` |
| Tool link | `tool0` |
| Movable joints, in order | `shoulder_pan_joint`, `shoulder_lift_joint`, `elbow_joint`, `wrist_1_joint`, `wrist_2_joint`, `wrist_3_joint` |
| Joint type | six revolute joints, local axis `[0, 0, 1]` in each joint frame |
| Joint limits | elbow `-pi` to `+pi`; the other five joints `-2pi` to `+2pi` (from the pinned description YAML) |
| Fixed joints | `base_link -> base_link_inertia` applies a rotation of `pi` about z; flange and `tool0` are fixed frames at the wrist |
| Units | metres and radians in the engine and validation; scenario files use degrees where stated |

Frame conventions checked by the comparison:

- A URDF joint origin is read as `xyz` plus `rpy`, with
  `R = Rz(yaw) @ Ry(pitch) @ Rx(roll)`. The joint motion is about the local
  axis after that origin.
- FK maps `base_link` to the TCP frame. The base frame is `base_link`; a base
  placement transform is applied outside FK as
  `T_world_tcp = T_world_base @ T_base_tool0(q) @ T_tcp`.
  The reference applies the same base transform through Robotics Toolbox's
  `robot.base` property.
- `tcp_offset` is a general 4x4 transform composed on the **right** of
  `tool0`: `T_tcp = T_tool0 @ T_offset`. A pure tool rotation changes the tool
  orientation and not the TCP origin; a tool translation changes the TCP
  origin and the linear Jacobian columns. Scenario `tool.tcp_offset_m` is a
  translation-only special case of this transform.
- The geometric Jacobian maps joint rates to `[linear; angular]` at the TCP,
  expressed in the base frame. `[linear]` is the velocity of the TCP origin;
  `[angular]` is the spatial angular velocity expressed in the base frame. A
  base-frame rotation left-multiplies both 3-row blocks.

## 3. Forward kinematics validation

**Dataset.** 746 configurations, seed **20261218**, generated by
`build_fk_cases` in `workcellfit/kinematics/crosscheck.py`. Every
configuration is inside the raw joint limits.

| Category | Configurations | What it covers |
| --- | ---: | --- |
| `home` | 1 | all joints zero |
| `reference` | 1 | `[0, -pi/2, 0, -pi/2, 0, 0]` |
| `random` | 400 | uniform random configurations inside the limits |
| `near_limits` | 60 | each joint at the lower or upper limit and at 1e-6, 1e-4, 1e-2 and 5% of its range from the limit, other joints random |
| `joint_combinations` | 84 | one-joint sweeps and all 15 joint pairs at low/high combinations |
| `tcp_frames` | 120 | six TCP offsets (identity, translations, pure rotation, rotation+translation, 180-degree rotation) on random configurations |
| `base_frames` | 80 | random translated and rotated base frames, with and without TCP offsets |

For every configuration, WorkcellFit's `forward_kinematics` pose is compared
with the Robotics Toolbox FK pose. Position error is the Euclidean distance
between TCP origins, in metres. Orientation error is the rotation angle of
`R_workcellfit^T R_reference`, in radians, computed from the rotation vector
so very small angles keep their precision.

| Statistic | Position error (m) | Orientation error (rad) |
| --- | ---: | ---: |
| Mean | 9.483e-17 | 1.042e-16 |
| Median | 7.850e-17 | 1.026e-16 |
| 95th percentile | 2.483e-16 | 2.128e-16 |
| 99th percentile | 4.450e-16 | 2.770e-16 |
| Maximum | 5.579e-16 | 3.721e-16 |

Maximum error by category:

| Category | Max position (m) | Max orientation (rad) |
| --- | ---: | ---: |
| `home` | 0.0 | 0.0 |
| `reference` | 7.090e-17 | 9.958e-17 |
| `random` | 4.475e-16 | 2.988e-16 |
| `near_limits` | 2.289e-16 | 2.833e-16 |
| `joint_combinations` | 1.804e-16 | 1.608e-16 |
| `tcp_frames` | 3.357e-16 | 3.721e-16 |
| `base_frames` | 5.579e-16 | 3.419e-16 |

**Tolerances and why they are reasonable.** The acceptance limits are
`1e-9 m` (1 nanometre) for position and `1e-9 rad` (about `5.7e-8` degrees)
for orientation. These are about 1.8 million and 2.7 million times the
largest observed errors, and both are far below real robot repeatability or
manufacturing accuracy (typically tens of micrometres). The observed errors
are consistent with float64 round-off through a chain of about nine rigid
transforms; they are not zero because floating-point operations differ in
order between the two implementations. No tolerance was loosened to make a
test pass.

**Near joint limits and configuration dependence.** The `near_limits` maximum
(2.289e-16 m) is not larger than the `random` maximum (4.475e-16 m); near
limits the error stays at float64 round-off. `tcp_frames` and `base_frames`
are also at the same level, so TCP composition and base-frame composition do
not add measurable error.

## 4. Jacobian validation

**Method.** The independent reference Jacobian is computed by central finite
differences of the Robotics Toolbox FK, not by WorkcellFit's FK:

- position column: `(p(q+h) - p(q-h)) / (2h)`;
- angular column: `rotvec(R(q+h) R(q-h)^T) / (2h)`, which is the spatial
  angular velocity in the chosen base frame;
- the same TCP offset and base transform are applied to the reference FK.

The main step is `h = 1e-6 rad`. The comparison is done on 58 configurations
from seed `20261219` (`seed + 1`): home, reference, 30 random configurations
with and without TCP offsets, 12 near-limit configurations, 8 near-singular
configurations (wrist or elbow angle at or near zero), and 6 base-frame
rotations/translations. Linear and angular rows are compared separately.

| Measure | Maximum absolute error |
| --- | ---: |
| Linear columns (`3 x dof`) | 3.281e-10 |
| Angular columns (`3 x dof`) | 2.039e-10 |
| Any entry | 3.281e-10 |

| Category | Configurations | Max linear error | Max angular error |
| --- | ---: | ---: | ---: |
| `home` | 1 | 1.210e-10 | 2.220e-16 |
| `reference` | 1 | 1.075e-10 | 8.227e-11 |
| `random` | 30 | 2.660e-10 | 1.871e-10 |
| `near_limits` | 12 | 2.127e-10 | 1.981e-10 |
| `near_singular` | 8 | 3.281e-10 | 2.034e-10 |
| `base_frame` | 6 | 2.526e-10 | 2.039e-10 |

**Step study.** Four fixed configurations were evaluated at four steps to
check that the residual is finite-difference error and not a frame or
Jacobian error:

| Step (rad) | Max linear error | Max angular error |
| --- | ---: | ---: |
| 1e-5 | 5.583e-11 | 3.870e-11 |
| 1e-6 | 2.185e-10 | 1.662e-10 |
| 1e-7 | 3.395e-09 | 3.715e-09 |
| 1e-8 | 2.695e-08 | 1.213e-08 |

The error grows when the step gets smaller than `1e-6` because subtractive
round-off in the reference poses is divided by `2h`; it grows at `1e-5` only
slightly because truncation error of the central difference is small there.
`1e-6` is therefore in a sound range. The acceptance limit is `1e-6`, about
3000 times the largest observed error (3.281e-10) and about 30 times the
error at the best step. It is not an arbitrary widening: the trend across
steps shows the expected truncation/round-off trade-off and no unexplained
discrepancy.

**TCP and frame conventions.** These checks are included in the 58 cases and
in `tests/test_kinematics_oracle.py`:

- a translated TCP offset changes the linear columns and matches the finite
  difference of the reference FK;
- a pure tool rotation leaves both the TCP origin and the Jacobian unchanged,
  as it must for a rigid rotation about the TCP origin;
- a base rotation transforms both the linear and angular blocks by the base
  rotation matrix and matches the reference with the same base transform;
- near-limit and near-singular configurations agree to the same level;
- the reference `jacob0` analytic Jacobian was not used as the expected
  value, so the comparison does not hide a shared convention between two
  analytic Jacobians. The finite-difference reference uses only FK poses.

## 5. Inverse kinematics validation

**Target generation.** All targets are generated by the **independent
reference FK** from known valid configurations, not by WorkcellFit FK. The
default solver call uses `inverse_kinematics` with its normal defaults
(`restarts=10`, `max_iterations=200`, position and rotation tolerance `1e-6`,
joint-limit margin `0.05` of each joint range). No exact recovery of the
original joint angles is required; only the end-effector pose and validity are
checked.

**Dataset.** 89 targets, seed `20261218` (the target generator uses
`seed + 3`):

| Category | Targets | Description |
| --- | ---: | --- |
| `home` | 1 | zero configuration target |
| `reference` | 1 | reference configuration target |
| `random` | 30 | random configurations inside 5% of each limit |
| `full_range` | 15 | random configurations over the full joint limits |
| `near_limits` | 12 | one joint 0.1% of its range from a limit |
| `near_singular` | 15 | wrist or elbow at or near zero (condition number up to about 2e17) |
| `tcp_frames` | 12 | random configurations with five non-identity TCP offsets (translation, pure rotation, rotation+translation) |
| `unreachable` | 3 | positions outside the proven reach bound |

**Outcome labels.** Each attempt gets one label:

- `success`: WorkcellFit reported success and the reference FK check
  passed;
- `failed_search`: the target is inside the conservative reach bound, but the
  solver did not find a solution with the stated budget;
- `proven_unreachable`: the target position is outside a mathematical upper
  bound derived by the triangle inequality from the sum of joint-origin
  translations plus the TCP translation norm. For the UR10e with identity TCP
  this bound is **1.6272927823831849 m** from the base origin. A target
  farther than that is unreachable for every joint configuration;
- `success_outside_bound`: would be a contradiction and is checked to be zero.

**Main result.**

| Outcome | Count |
| --- | ---: |
| `success` | 83 |
| `failed_search` | 3 |
| `proven_unreachable` | 3 |
| `success_outside_bound` | 0 |
| Reachable targets | 86 |
| Reachable success rate | **83 / 86 = 96.5%** |

| Category | Tested | Success | Failed search | Proven unreachable |
| --- | ---: | ---: | ---: | ---: |
| `home` | 1 | 1 | 0 | 0 |
| `reference` | 1 | 1 | 0 | 0 |
| `random` | 30 | 30 | 0 | 0 |
| `full_range` | 15 | 15 | 0 | 0 |
| `near_limits` | 12 | 12 | 0 | 0 |
| `near_singular` | 15 | 12 | 3 | 0 |
| `tcp_frames` | 12 | 12 | 0 | 0 |
| `unreachable` | 3 | 0 | 0 | 3 |

The three unreachable targets are at 2.127, 2.127 and 1.877 m from the base
origin, all beyond the 1.627 m bound. All three failed as expected. This is
unreachability by a proven bound, not an inference from failed attempts.

**Pose errors of successful solutions.** Errors below are from the solver's
final pose; the same solutions checked with the **reference** FK agree to
about `1e-15` (the last digits differ only by round-off). All 83 successful
solutions have both errors below the solver's `1e-6` tolerances.

| Statistic | Position error (m) | Orientation error (rad) |
| --- | ---: | ---: |
| Mean | 1.209e-07 | 7.648e-08 |
| Median | 7.364e-09 | 1.094e-09 |
| 95th percentile | 8.977e-07 | 6.221e-07 |
| 99th percentile | 9.639e-07 | 9.069e-07 |
| Maximum | 9.954e-07 | 9.934e-07 |

The largest orientation error is about `5.69e-5` degrees. The largest position
error is about `0.995` micrometre. These are solver stopping tolerances, not
model agreement errors: when the solver is started at the generating
configuration, the residual is about `1e-16`.

**Joint-limit compliance.** All 83 successful solutions comply with the raw
joint limits and with the 5% margin: 0 violations under the margin and 0
violations under the raw limits. The solver clips each update into the
shrunk bounds, so compliance of returned solutions is expected; the check
confirms that neither the clipping nor the success tolerance lets a solution
escape the limits. All 12 near-limit targets succeeded at the default margin;
the `full_range` targets also succeeded by finding solutions inside the margin
or, when needed, at another branch inside the limits.

**Behaviour across initial configurations.** A single-start study on 20
ordinary reachable targets (random, full-range and TCP-frame categories), one
restart per call:

| Initial guess | Successful single starts |
| --- | ---: |
| centre of the shrunken limits | 19 / 20 |
| generating configuration `q_true` | 20 / 20 |
| random start A | 12 / 20 |
| random start B | 12 / 20 |

The solver is sensitive to its start when only one start is allowed, which is
why the production default uses ten restarts. With the default ten restarts,
all 30 `random`, all 15 `full_range`, all 12 `near_limits` and all 12
`tcp_frames` targets succeeded.

**Near-singular and difficult targets.** Three of the 15 near-singular targets
failed within the default budget. They were investigated with the same
targets and solver, without changing any engine code:

| Target | Condition number at `q_true` | Default result | 20 restarts | 500 iterations (10 restarts) | Start at `q_true` |
| --- | ---: | --- | --- | --- | --- |
| 61 | 4.45e4 | fail: 3.30e-6 m / 7.75e-6 rad after 200 iterations | fail | fail: 2.50e-6 m / 5.65e-6 rad | success, residual 2.5e-16 m |
| 69 | 4.32e16 | fail: best 7.73e-3 m / 2.42e-2 rad | success: 8.25e-7 m / 1.29e-7 rad | fail | success, residual 7.9e-17 m |
| 71 | 9.58e4 | fail: best 0.193 m / 1.08e-5 rad | success: 8.15e-7 m / 1.45e-7 rad | fail | success, residual 0.0 m |

Target 61 is the wrist-singular case (`wrist_2 = -1e-4 rad`). Its residual
decreases slowly with more iterations under the fixed damping of `1e-3`, so
it does not reach the `1e-6` tolerance in 200 or 500 iterations; it is solved
immediately from the generating configuration, and its returned pose is not
wrong. Targets 69 and 71 are elbow-singular/near-singular cases; they were
solved when the restart budget increased to 20. An additional retry with
`margin_fraction=0` and a different restart stream solved targets 69 and 71
but not 61. That retry changes both the margin and the random stream, so it
does not isolate the cause; the restart-stream evidence and the `q_true`
start show that these are search failures of the numeric solver, not a frame,
TCP or reference mismatch.

**IK limitation statement.** A failed search here is not a proof that the
target is unreachable. Only the three targets outside the triangle-inequality
bound are labelled proven unreachable. No analytic IK branch exists in
WorkcellFit, so this validation cannot confirm that every physically
reachable pose is reachable or that all IK solution branches were found.

## 6. Known discrepancies and code changes

No genuine implementation bug was found in the forward kinematics, TCP
composition, base-frame composition, geometric Jacobian, or in the IK pose
checking for successful solutions. WorkcellFit FK and Jacobian match the
independent reference at float64 round-off / finite-difference noise, and
every successful IK solution is confirmed by the independent FK. Therefore no
engine code was changed and no tolerance was loosened.

The only non-success events are the three near-singular IK search failures
described in section 5. They are treated as solver convergence/restart-budget
limitations of the existing damped-least-squares IK, not hidden by changing
the acceptance rule. Increasing restarts or starting near the target solves
two of three; the wrist-singular case converges slowly under the fixed
damping. Changing the solver damping or restart schedule is a product
decision that would change scenario results and is outside this validation
task.

New files and tests added for this milestone:

- `workcellfit/kinematics/crosscheck.py`: validation-only oracle wrapper,
  deterministic datasets, finite-difference reference Jacobian, metrics,
  IK runner and report builder. It imports the oracle only inside functions.
- `scripts/kinematics_validation.py`: reproducible report script and JSON
  output.
- `tests/test_kinematics_validation.py`: tests that run without the oracle
  (metrics, reach bound, deterministic datasets, TCP/frame conventions,
  classification).
- `tests/test_kinematics_oracle.py`: optional comparison tests against
  Robotics Toolbox.
- `scripts/check.py`: adds an optional `kinematics validation` step that skips
  when the oracle is not installed.
- `docs/FK_IK_VALIDATION.md`, `BENCHMARKS.md`, `STATUS.md`, `PROJECT.md`,
  `AGENTS.md`, `README.md`: evidence and scope updated.

The validation script returned exit code 0 with all eight report checks
passing. The final `status` in `results/kinematics_validation.json` is `ok`.

## 7. Limitations and untested areas

- **One robot, one chain.** Only the bundled UR10e `base_link -> tool0` chain
  was compared with the independent reference. Prismatic and continuous joints,
  other robots, custom URDFs, branched chains and parser edge cases are not
  covered by the independent comparison. They remain covered only by local
  unit tests.
- **Finite samples.** The FK result is exact-looking on 746 configurations,
  not a proof for every configuration. The Jacobian result is on 58
  configurations at a finite-difference step, not an analytic proof. The IK
  result is on 89 targets, not a statement about all possible targets.
- **xacro and geometry.** The reference uses `xacrodoc` to expand the same
  pinned source, and mesh/visual/inertial elements are stripped. The
  comparison therefore validates the kinematic chain and limits, not the
  graphical meshes, collision geometry, inertia or the full xacro language.
- **Base frames.** WorkcellFit has no base-transform argument inside
  `forward_kinematics`; base placement is applied by callers. The comparison
  checks the composition `T_base @ FK(q)` and the reference base transform.
  It does not re-run the whole placement grid against an independent planner.
- **TCP frames.** Arbitrary 4x4 tool offsets are covered by the direct
  functions. The scenario YAML only exposes a translation `tcp_offset_m`; tool
  rotation from a scenario file is not a current feature.
- **Jacobian scope.** Only the geometric Jacobian `[linear; angular]` in the
  base frame at the TCP is checked. Derivatives of manipulability, joint
  velocities with joint limits, dynamics, singular-value tolerances and
  time-stepping behaviour are not validated here.
- **IK scope.** The solver is numerical and restart-based. The test does not
  require the original joint configuration, does not check which branch is
  selected, and does not validate path-continuous IK (`pathik.py`), joint-space
  continuity, collision or welding constraints against an independent library.
  Near-singular convergence depends on the restart stream; a different machine
  with different float rounding could change individual failed searches.
- **Unreachability.** Only positions beyond the conservative triangle-inequality
  reach bound are proven unreachable. Orientation constraints and exact
  workspace boundaries are not analytically classified. Failed searches inside
  the bound are labelled `failed_search`, not unreachable.
- **Reference environment.** `roboticstoolbox-python` 1.5.0 was installed with
  Python 3.13 in a separate environment because that is the available wheel;
  the project runtime and CI remain Python 3.11. The oracle is not a runtime
  dependency and the normal test suite runs without it.

## 8. Files to study

- `workcellfit/kinematics/fk.py`: chain loop, joint origin/axis and TCP
  composition.
- `workcellfit/kinematics/jacobian.py`: geometric Jacobian columns.
- `workcellfit/kinematics/ik.py`: damped least-squares update, restarts,
  clipping and tolerances.
- `workcellfit/robots/urdf.py`, `workcellfit/robots/xacro.py`,
  `workcellfit/robots/catalog.py`: URDF/XACRO loading and the UR10e chain.
- `workcellfit/transform.py`: rotation, rpy and rotation-vector helpers.
- `workcellfit/kinematics/crosscheck.py`: deterministic validation datasets,
  reference wrapper and report logic.
- `scripts/kinematics_validation.py`: run the full comparison and write JSON.
