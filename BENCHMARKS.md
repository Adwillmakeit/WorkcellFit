# Engineering benchmarks

This file records what WorkcellFit measured, with the settings to repeat it. It
is not a feature checklist; `STATUS.md` is that. Each record states the commit,
the machine, the scenario, the number of candidates, the outcome, the runtime
and the sampling.

A benchmark shows what the code did on one machine. It is not a guarantee for
another cell, robot or computer. Collision results are sampled, never
continuous.

**Commit:** `474d228` (independent FK, Jacobian and IK validation) on top of
`abd12d0` (v1 docs), `b15467d`, `3542798`, `2fc7128` (v1 browser application
and API), `cab77ae` (welding process constraints), `c81eac5`
(collision-enabled robustness), `e8dba7a` (collision validation) and `87c697d`
(adaptive sampling). Each benchmark record names the commit it was measured on.

**Environment:** Windows 11, Git Bash, Python 3.11.9, numpy 2.4.6, scipy
1.17.1, PyYAML 6.0.4, pytest 9.2.0. Runtimes include Python start-up. A rerun
can differ by a few percent. The cross-check also uses python-fcl 0.7.0.11,
installed in a separate environment and never in the project environment.

## 1. Current capabilities measured here

- Base-pose grid search over x, y, z and yaw.
- Per-waypoint reach and joint-limit check, and path-continuous IK.
- Collision screening with convex hulls and box fixtures.
- Sampled path collision between waypoints, with a configurable joint step and
  adaptive refinement near obstacles.
- Dense continuity re-check and tool deviation.
- Monte Carlo robustness over base and part pose error, kinematic-only or with
  sampled collision per trial.
- First-blocking failure categories for robustness trials: `kinematic_failure`,
  `joint_limit_failure`, `path_discontinuity`, `collision_failure`,
  `evaluation_error`.
- One outcome label set shared by the grid, the JSON/CSV export and the page:
  `feasible`, `kinematic_failure`, `collision_failure`, `orientation_failure`,
  `unevaluated`.
- Welding work-angle and travel-angle constraints with explicit frame
  conventions, sampled angular tolerances and `orientation` failures.

## 2. Reproducible scenarios

Run any row with:

```bash
./.venv/Scripts/python -m workcellfit scenarios/<name>.yaml --out results/bench
```

| Scenario | Commit | Candidates | Feasible | Failed | Failure categories | Wall time | Notes |
| --- | --- | ---: | ---: | ---: | --- | ---: | --- |
| `straight_seam.yaml` | `87c697d` | 6 | 6 | 0 | none | 2.79 s | no collision, no path stage |
| `collision_seam.yaml` | `87c697d` | 1 | 1 | 0 | none | 6.73 s | adaptive path collision, 9 states |
| `path_seam.yaml` | `87c697d` | 1 | 1 | 0 | none | 4.22 s | dense factor 4 passed |
| `robust_path_seam.yaml` | `87c697d` | 1 | 1 | 0 | none | 4.77 s | 5 robustness trials |
| `robust_compare.yaml` | `87c697d` | 3 | 3 | 0 | none | 5.24 s | 3 trials on 3 placements |
| `robust_collision_demo.yaml` | `c81eac5` | 3 | 1 | 2 | 2 collision | 240 s | 100 robustness trials; 39 collision failures; see section 6 |
| `welding_seam.yaml` | `cab77ae` | 3 | 2 | 1 | 1 orientation | 26.1 s | work 10 +/- 3, travel 10 +/- 3, step 3, spin 4; see section 7 |
| `welding_orientation_failure.yaml` | `cab77ae` | 2 | 1 | 1 | 1 orientation | 14.8 s | desired axis from seam, tolerances +/- 2, step 2, spin 2; see section 7 |

The failure categories in the whole engine are the outcome labels
(`feasible`, `kinematic_failure`, `collision_failure`, `orientation_failure`,
`unevaluated`) plus the failure reasons `unreachable`, `joint_limit`,
`collision`, `discontinuous` and `orientation`. The first five example scenarios
above have no failures; the failure paths are exercised by the unit tests and
by the demonstrations below.

### Details

- `straight_seam`: 6 of 6 bases feasible; best minimum manipulability 0.1760.
- `collision_seam`: 1 of 1 feasible; collision checked between waypoints;
  adaptive, resolution 0.050 rad, max 20 samples, min 0.010 rad. The path
  check sampled 9 states and refined 0. Minimum clearance 20.7 mm
  (`self:base_link_inertia-upper_arm_link`). Feasible does **not** mean
  collision-free in general; it means no collision at the checked states.
- `path_seam`: dense re-check passed. Sparse 3 to dense 9 waypoints; largest
  joint step 2.86 degrees; largest tool deviation 0.2091 mm, 0.0000 degrees.
  Dense runtime 1.18 s.
- `robust_path_seam`: 1 placement, 5 of 5 trials passed (100%); 95% Wilson
  interval 57% to 100%; robustness runtime 1.75 s. Five trials cannot show
  95% reliability. Collision was not checked in that scenario.
- `robust_compare`: 3 placements, 3 of 3 trials each (100%); 95% Wilson
  intervals 44% to 100%; robustness runtime 1.87 s.

## 3. Collision sampling: before and after

`scripts/path_collision_demo.py` builds one real UR10e move (joint 1 turns
0.00 to 1.40 rad) and one 40 mm box just outside the link at 0.75 rad. Both
endpoint configurations are clear. The box sits between the states of the old
coarse sampler.

Run (commit `87c697d`):

```bash
./.venv/Scripts/python scripts/path_collision_demo.py
```

| Configuration | Collision found | Interior samples | Refined | Min clearance | Runtime |
| --- | --- | ---: | ---: | ---: | ---: |
| uniform 0.100 rad (old default) | **no** | 13 | 0 | 3.1 mm | 0.30 s |
| adaptive 0.100 rad | **yes** | 18 | 5 | 0.0 mm | 0.45 s |
| uniform 0.050 rad | yes | 19 | 0 | 0.0 mm | 0.33 s |
| adaptive 0.050 rad | yes | 19 | 0 | 0.0 mm | 0.33 s |
| uniform 0.010 rad | yes | 139 | 0 | 0.0 mm | 2.72 s |

Read this as: the old uniform 0.10 rad pass **accepted** a path that the
adaptive pass and the finer passes **rejected**. Adaptive refinement found it
with 5 extra states and about 0.15 s more than the coarse pass. The 0.010 rad
pass found it with 139 interior states and about 9 times the coarse runtime.

The reported collision is
`thin-obstacle:wrist_1_link (between waypoints 1 and 2)`, at sample 10,
fraction 0.536 of the move. No method here proves that the path is free of
collision between states; the table shows only what each sampler found.

## 4. Collision validation: analytic ground truth

`tests/test_collision_ground_truth.py` checks the distance function against
formulas written directly in the test. No collision library and no GJK code
produces the expected value.

| Case | What is checked | Expected |
| --- | --- | --- |
| Axis-aligned boxes, one axis | 4 offsets | `sum of per-axis gaps`, norm |
| Axis-aligned boxes, two or three axes | 4 size and offset pairs | same axis-gap formula |
| Overlapping boxes | 4 offsets | 0 |
| Exactly touching boxes | face contact and edge contact | 0, labelled collision |
| Small clearances | 1e-2 to 1e-8 m | the gap, within 1e-10 m |
| Gap below 1e-9 m | 1e-10 m | reads 0; documented numerical floor |
| Symmetry and translation | same pair both ways, shifted by 1 m and by 1000 m | same distance |
| Cube rotated 45 degrees about z | against a box face | `d - h*sqrt(2) - h` |
| Two cubes rotated 45 degrees | along x | `d - 2*h*sqrt(2)` |
| Yaw-rotated box, 8 angles | extreme edge against a box face | the gap |
| Freely rotated tetrahedron | extreme vertex against a box face | the gap |
| Octahedron and box | support along x | 1.000 m |
| Rotated cube at face contact | 45 degrees, exact touch | 0, labelled collision |

All 37 cases pass. The largest absolute error seen in these cases is below
`1e-12` m. Two behaviours are worth stating:

- **Touching is a collision in WorkcellFit.** The engine treats a distance at
  or below `1e-9` m as contact. That is the conservative choice for a
  screening tool.
- **The distance floor is about 1 nm.** A gap of `1e-10` m reads as 0,
  because the algorithm stops when the closest point is within `1e-9` m of
  the origin. No robot cell has features at that scale.

## 5. Collision validation: independent engine

### GJK and FCL, in plain words

Both engines answer one question: how far apart are two convex shapes?

- **GJK** (Gilbert, Johnson, Keerthi) works with *extreme points*. For any
direction it asks each shape for its farthest vertex. It puts a few such
points in a small shape (a point, a line, a triangle, a tetrahedron) and
moves that shape toward the origin of the *difference* of the two bodies.
If the origin is inside the small shape, the bodies overlap. If not, the
distance to the nearest face is the clearance. Our version is about 90 lines
of NumPy in `workcellfit/collision/gjk.py` and was written for this project.
- **FCL** (Flexible Collision Library) is a widely used C++ library, and
  python-fcl wraps it. It also uses GJK for convex pairs, but with its own
  C++ implementation, its own simplex solver, a precomputed convex mesh and
  bounding-volume tree, and an extra step (EPA) that reports how deep two
  bodies overlap. MoveIt and other robotics stacks use FCL.

So the two are not the same program. They share the *idea*, not the code,
the arithmetic or the author. A match is good evidence that our support
function, simplex handling, tolerance and transform use are correct. It is
not proof of the hull, the URDF or the kinematics: both engines receive the
same convex hulls, so a wrong hull would pass both. Only the analytic tests
are independent of the whole collision idea.

### Method

`scripts/collision_validation.py` builds a fixed-seed dataset and sends each
pair to both engines with the same data:

- same local vertex cloud for each body;
- same 4x4 world pose (GJK transforms the vertices, FCL takes `Transform(R, t)`
  from the same matrix);
- FCL uses `fcl.Convex` of the convex hull, so it sees the same convex body,
  not a primitive approximation;
- FCL's distance is clamped at 0 because it returns a negative penetration
  depth for overlapping bodies.

Categories: separated, near-contact, exact touching, overlapping, translated,
rotated (boxes and random hulls), and UR10e link hulls against 60 mm box
fixtures from random joint configurations.

### Install and run

python-fcl 0.7.0.11 installed from a wheel
(`cp311-cp311-win_amd64`) in a separate virtual environment with no compiler
step. It is never added to the project environment and never imported by an
engine module.

```bash
python -m venv "$LOCALAPPDATA/Temp/wcf-fcl-venv"
"$LOCALAPPDATA/Temp/wcf-fcl-venv/Scripts/python" -m pip install python-fcl scipy pyyaml pytest
PYTHONPATH=. "$LOCALAPPDATA/Temp/wcf-fcl-venv/Scripts/python" \
    scripts/collision_validation.py --json results/collision_validation.json
```

### Result, seed 20261213

| Measure | Value |
| --- | ---: |
| Comparisons | 82 |
| Label agreement | 78 of 82 (95.1%) |
| False negatives (GJK clear, FCL colliding) | 0 |
| False positives (GJK colliding, FCL clear) | 4 |
| of those, exact-contact differences | 4 |
| Mean absolute clearance error | 4.4e-18 m |
| Maximum absolute clearance error | 5.6e-17 m |
| Unresolved disagreements | 0 |
| GJK total time | 0.08 s |
| FCL total time | 0.29 s |

Per category, all 82 comparisons agree on collision state except the four
exact-touch pairs. The 4 touch pairs give 0.0 m in both engines, so the
distance is identical; only the label differs, because FCL's `collide()` needs
real overlap while WorkcellFit calls distance zero a collision. That is a
convention, not an error, and it is conservative.

The same dataset with seeds 7 and 99 gives the same counts, no false
negatives, no unresolved rows, and a maximum error of 1.1e-16 and 6.9e-17 m.
The largest error is float64 round-off in the last bit of a metre value.

Per-category results, seed 20261213:

| Category | Pairs | Label agreement | Max error | GJK time | FCL time |
| --- | ---: | ---: | ---: | ---: | ---: |
| separated | 20 | 20 | 0.000000 mm | 0.011 s | 0.056 s |
| near-contact | 12 | 12 | 0.000000 mm | 0.005 s | 0.035 s |
| touching | 4 | 0 | 0.000000 mm | 0.001 s | 0.008 s |
| overlapping | 8 | 8 | 0.000000 mm | 0.017 s | 0.024 s |
| translated | 10 | 10 | 0.000000 mm | 0.005 s | 0.027 s |
| rotated | 16 | 16 | 0.000000 mm | 0.024 s | 0.048 s |
| robot-link | 12 | 12 | 0.000000 mm | 0.034 s | 0.149 s |

FCL is about four times slower here because each call builds the convex
shape and its bounding-volume tree. That is a setup cost in this harness, not
a fair engine-speed comparison.

### What the numbers support, and what they do not

Supported:

- The GJK distance for convex hulls agrees with an independent implementation
  to float64 precision on 82 pairs, including robot link hulls and rotated
  bodies.
- No false negative was found in any of the three seeds.
- Axis-aligned clearances match a closed-form formula.

Not supported:

- That the convex hull is a good model of the real link. Both engines use the
  same hull.
- That the URDF, the collision mesh origins or the forward kinematics match
  the physical robot.
- That a sampled path is collision-free. This work validates one distance
  call; it says nothing about what happens between two sampled joint states.
- That FCL is a certified oracle. It is a second implementation, not a
  standard.

The analytic tests do not share FCL's GJK idea, so a shared conceptual error
in both engines would still fail those tests.

## 6. Collision-enabled robustness experiment

### Method

`scripts/robustness_collision_compare.py` loads one scenario, runs its grid,
then runs the same robustness test twice on the same placements, perturbation
ranges and seed:

- **A: kinematic only.** Collision is disabled.
- **B: kinematic plus collision.** The scenario's sampled path collision check
  runs in every trial.

A trial succeeds only when every enabled check passes: reach/IK, joint limits,
path continuity and, in B, sampled collision. Each failed trial is put in one
category by its first blocking reason. The same perturbation offsets are used
in A and B, so the difference shows the effect of collision. Runtimes are
measured once on the development machine and include the robustness runs only
(not Python startup or the grid search).

**Configuration** (`scenarios/robust_collision_demo.yaml`): UR10e, straight
3-waypoint seam at z = 0.50 m, `spin_samples: 4`, `restarts: 2`, path
`max_joint_jump_deg: 40`, `seeds_per_layer: 1`; grid x = -0.2 to 0.0 m in
0.1 m steps, y = z = 0, yaw = 0; one 80 mm box fixture `column` at
(-0.12, 0.0, 0.20) m; `self_collision: true`; adaptive sampling with
resolution 0.050 rad, minimum resolution 0.010 rad, max 20 samples per
segment, 4 refinement rounds, clearance threshold 0.020 m; robustness
100 trials, seed 20261216, required success rate 0.95, max 1 placement; base
ranges x -0.02..0.02 m, y -0.01..0.01 m, yaw -1..1 deg; part ranges x and y
-0.01..0.01 m.

```bash
./.venv/Scripts/python scripts/robustness_collision_compare.py \
    scenarios/robust_collision_demo.yaml \
    --json results/robust_collision_experiment.json
```

### Result, seed 20261216

| Measure | A: kinematic only | B: kinematic + collision |
| --- | ---: | ---: |
| Trials | 100 | 100 |
| Successes | 100 | 61 |
| Observed pass rate | 100.0% | 61.0% |
| 95% Wilson interval (approximate) | 96.3% to 100.0% | 51.2% to 70.0% |
| Additional failures caused by collision | — | 39 (39.0% of trials) |
| kinematic_failure | 0 (0.0%) | 0 (0.0%) |
| joint_limit_failure | 0 (0.0%) | 0 (0.0%) |
| path_discontinuity | 0 (0.0%) | 0 (0.0%) |
| collision_failure | 0 (0.0%) | 39 (39.0%) |
| evaluation_error | 0 (0.0%) | 0 (0.0%) |
| Collision samples evaluated | 0 | 2079 (1530 refined) |
| Runtime | 19.915 s | 314.482 s |
| Runtime ratio | 1.0 | 15.79 |

Grid result for the same scenario: base x = -0.2 m and x = -0.1 m are
`collision_failure` (red, `column:shoulder_link`); base x = 0.0 m is
`feasible` (green) with a nominal clearance of 3.6 mm. This is the requested
example: the x = 0.0 m placement is kinematically robust (100 of 100 trials)
but loses feasibility when collision is enabled (61 of 100). The existing
coloured placement grid and the JSON/CSV reports use the same outcome labels;
no new visualization was added. In the collision-enabled run all 39
additional failures have `collision_failure` as their first blocking reason;
the other four categories stay at zero.

### What the numbers mean and do not mean

- **Additional failures:** 39 of 100 perturbed poses pass the kinematic check
  and collide with the column. The offsets are the same in both runs.
- **Runtime:** collision-enabled robustness took about 15.8 times longer here
  because each trial checked 2079 states in total, 1530 of them added by
  adaptive refinement near low clearance. This ratio belongs to this
  near-boundary fixture and these settings. A farther fixture would cost less
  and collide less often; a coarser, non-adaptive setting would cost less and
  could miss collisions. A separate CLI run of the same scenario measured
  230.8 s for the collision-enabled robustness step and 240 s wall time with
  the grid; runtimes vary with machine load as well as settings.
- **Sample size:** 100 trials give a rate step of 1% and a Wilson interval of
  roughly 10 percentage points at 61%. The interval is approximate because the
  trials share one perturbation stream and one IK random stream. One placement
  and one seed are measured. This is an observed screening result, **not** a
  guaranteed real-world reliability percentage. More trials and other seeds
  would tighten the estimate.
- **Sampling:** collision is sampled at the stated adaptive settings, never
  continuous. A thin obstacle can still sit between two checked states, and
  `max_samples` can cap long segments. Robot links are convex hulls and the
  fixture is a box; the 3.6 mm nominal clearance is deliberately near the
  perturbation size.
- **Base pose fix:** probing for this experiment showed that collision checks
  used link frames in the base frame and ignored `base_pose`, so a moved base
  did not change collision with a world fixture. This change passes `base_pose`
  to the collision checker (`test_base_pose_places_robot_in_world_for_collision`),
  so base perturbations now affect collision. Earlier records in this file used
  the identity base pose or no collision, so they are not affected.

## 7. Welding process constraints: analytic checks and examples

This section measures the welding process constraint added in commit
`cab77ae`. It is a correctness and screening record, **not** industrial
welding validation.

### Method

- `processes/base.py` defines the small process interface. The core engine
  supplies seam positions, travel tangents, outward surface normals and the
  TCP frame. The welding constraint supplies sampled acceptable tool `+Z` axes
  and checks actual tool `+Z` axes from forward kinematics.
- Conventions are in `workcellfit/processes/welding.py` and `PROJECT.md`
  section 16.15. Work angle is measured from `-N` toward `L = N x T` in the
  plane perpendicular to the seam tangent. Travel angle is measured from `-N`
  toward the travel tangent `T` in the plane perpendicular to `L`.
- `tests/test_process_welding.py` has 23 tests. The expected axes and angles
  for the analytic cases are calculated directly in the test from the
  documented formulas; they do not call the production angle helpers.

| Analytic case | What it verifies |
| --- | --- |
| Zero angles | Tool `+Z` is exactly `-N` |
| Work angle alone | Analytic transverse-plane vector `(0, sin a, -cos a)` and round trip |
| Travel angle alone | Analytic longitudinal vector and both sign directions |
| Combined angles | Documented `-N + tan(a)L + tan(b)T` formula and round trip |
| Surface normal projection | Orthonormal right-handed `(T, L, N)`, `L = N x T`, determinant +1; parallel normal rejected |
| Part-pose transform | Positions and tool axes transform rigidly; spin changes x/y but not tool `+Z` |
| Reversed seam | `T` and `L` reverse; a narrow reversed limit rejects the forward torch axis |
| Tolerance boundaries | Exact boundary passes; just inside passes; outside by 0.001 degree fails with `orientation` |
| Candidate grid | Nominal and tolerance levels are generated; every candidate passes the check |
| Valid and invalid orientations | Straight-in passes; pointing away or wrong tilt gives a clear `orientation` violation |
| Full path and middle waypoint | Full path passes; a corrupted middle pose is located at waypoint index 1; the solver rejects an orientation violation at the middle waypoint |
| Failure classification | Vertical torch baseline passes, 45 degree travel-angle limit fails as `orientation`; no-process legacy behavior is unchanged |
| Dense and export integration | Dense seam keeps the process; JSON/CSV include configuration, conventions, checked/not-checked and process columns |

### Example runs

Run either scenario with:

```bash
./.venv/Scripts/python -m workcellfit scenarios/<name>.yaml --out results/bench
```

| Scenario | Settings | Candidates | Feasible | Orientation failures | Wall time |
| --- | --- | ---: | ---: | ---: | ---: |
| `welding_seam.yaml` | Work 10 +/- 3 deg, travel 10 +/- 3 deg, step 3 deg, 4 spin samples, 2 waypoints, path restarts 2 | 3 | 2 | 1 | 26.1 s |
| `welding_orientation_failure.yaml` | Explicit torch axis about work 30 deg / travel 20 deg, tolerances +/- 2 deg, step 2 deg, 2 spin samples, 2 waypoints, path restarts 2 | 2 | 1 | 1 | 14.8 s |

Grid details:

- `welding_seam.yaml`: x = 0.00 m feasible, x = 0.15 m feasible, x = 0.30 m
  `orientation_failure` at waypoint 0. Best minimum manipulability 0.1300.
- `welding_orientation_failure.yaml`: x = 0.00 m feasible, x = 0.45 m
  `orientation_failure` at waypoint 0. Best minimum manipulability 0.1049.
- Both scenarios have collision disabled, path continuity enabled and the
  samples listed above. The JSON `checked` list names work angle, travel angle,
  torch orientation and path continuity. `not_checked` names collision,
  `continuous_orientation_guarantee` and `industrial_welding_validation`.

### What the numbers mean and do not mean

- **Meaning of a pass:** at every seam waypoint, at least one sampled tool
  orientation inside the angular window has an IK solution and the chosen path
  stays within the joint-jump limit. A failure reason `orientation` means no
  process-valid sampled frame was reached at that waypoint.
- **Sampling:** the angular tolerance is a finite grid. `angle_step_deg` sets
  the spacing; without it the nominal and both bounds are sampled. A finer
  grid can find a path a coarse grid misses and costs more runtime. This is not
  continuous orientation coverage.
- **Numerical boundary slack:** 0.0001 degree absorbs IK rotation residual on
  an exact tolerance boundary. It is far below a practical welding tolerance.
- **Runtime:** these are machine-specific wall times on the development
  machine. The failure cases cost more because all sampled orientations are
  tried before the waypoint is rejected.
- **Scope:** the examples use synthetic flat-plate geometry, one robot, one
  base grid and no collision. They do not validate torch hardware, stand-off,
  heat input, weld quality, distortion, weld procedure or safety.
- **Not a guarantee:** results are a screening aid. Do not present these
  numbers as industrial welding validation.

## 8. Grid and page: manually observed

These two results were made by hand in Chromium on commit `9746467` plus the
adaptive sampling change before it was committed as `87c697d`. They were **not** produced by an automated benchmark,
and there is no script that reproduces them exactly.

| Observation | Result | Date |
| --- | --- | --- |
| 2 by 2 base grid, 3 yaw values, collision on with a 600 x 600 x 300 mm box at z = 650 mm | 5 of 12 feasible; 3 collision failures; 4 kinematic failures; all four grid colours shown. Selecting a collision cell listed the per-yaw outcome and "upper arm hits table". | 13 Dec 2026 |
| 1 base, 5 waypoints, 8 spin samples, adaptive path step 0.050 rad, 60 mm box at x = -332, y = -119, z = 750 mm | Outcome `collision_failure`; detail "wrist 3 hits table between waypoints 1 and 2"; 20 path samples, 12 from refinement; closest 0.0 mm; page time 1.9 s. | 13 Dec 2026 |

The second row is the improved sampling shown in the existing page. The API
returned the same data, so the label is not a separate drawing.

## 9. Known limitations

- Every collision result is sampled. A thin obstacle can sit between two
  checked states. Adaptive refinement reduces this risk; it does not remove it.
- Robot links are convex hulls and fixtures are boxes. Clearance is a
  distance to those simplified bodies.
- `max_samples` caps the interior states per segment. When the cap is hit, the
  step is coarser than `resolution`; refinement spends the remaining budget
  only near collisions or low clearance.
- Adaptive refinement adds runtime. The demo shows about 50% more time than
  the coarse pass for a 0.15 s gain in detection in that case.
- Robustness is sampled. Collision-enabled robustness adds sampled collision
  per trial (`robust_collision_demo.yaml`), but the interval is approximate
  and the pass rate is observed, not a guarantee.
- The web layer checks collision at each solved waypoint and between
  consecutive solved waypoints. It does not run the full layered path search.
- The collision *arithmetic* is cross-checked against Python-FCL and against
  analytic formulas. The hull approximation, the URDF data and the kinematics
  are not validated by that cross-check.
- Welding orientation limits are sampled and gate orientation only. Stand-off,
  torch geometry, heat input and weld quality are not checked; no industrial
  welding validation was done.
- FK, Jacobian and IK are cross-checked against Robotics Toolbox for Python
  in section 12, with the scope limits stated there. The repository CI
  workflow ran on `master` at commit `3841f66` and passed. The v1 product,
  independent validation and documentation refresh were later integrated into
  `master` and pushed; `scripts/check.py` passed locally before that push
  (250 passed, 2 optional tests skipped).
- These numbers are for one robot, one machine and synthetic geometry. They
  are not an industrial validation and not a safety claim.

## 10. What is not measured

- Clearance accuracy against real CAD meshes, as opposed to convex hulls of
  those meshes.
- Detection probability of adaptive sampling over many random obstacles.
- Runtime on a larger grid with collision on (the largest measured grid above
  is 12 placements, by hand).
- Robustness with collision enabled on larger grids, multiple seeds and
  additional fixtures.
- Penetration depth. WorkcellFit reports zero for every overlap; FCL's
  negative depth is clamped away on purpose.
- Welding angle limits against a real torch, a real weld procedure or a
  validated offline programming tool. No welding standard or cell data was
  used.
- A sensitivity sweep of angular `angle_step_deg` and `spin_samples` for the
  welding examples.

## 11. v1 browser application and API parity (December 2026)

Environment: Windows development machine, Python 3.11.9, numpy 2.4.6,
scipy 1.17.1, PyYAML 6.0.4, Edge headless driven through the browser debugging
protocol at 1440 px and 420 px. The helper scripts stayed outside Git and
were not part of the product. No JavaScript exception was reported by the
page during the run.

Browser checks with the real example scenarios:

| Check | Result |
| --- | --- |
| `welding_seam.yaml` grid | 2 of 3 bases feasible; x = 300 mm fails process orientation at waypoint 1; path and welding orientation checked; collision not checked |
| `welding_seam.yaml` feasible placement x = 0, y = 0 | Feasible; kinematics, joint limits, path continuity and process orientation passed; collision not checked; robustness not evaluated |
| `collision_seam.yaml` | 1 of 1 feasible; collision passed with 9 state samples and 20.7 mm closest clearance; process orientation not applicable |
| `welding_orientation_failure.yaml` | 1 of 2 feasible; x = 450 mm fails process orientation at waypoint 1 |
| `robust_collision_demo.yaml` grid | 1 of 3 feasible; 2 collision failures; x = 0 feasible |
| Robustness from the page (20 trials, seed 20261216, collision on) | 13 of 20 successful (65.0 %); 95 % Wilson interval 43.3 %–81.9 %; 7 `collision_failure` (35.0 %), other categories 0; 477 samples (360 refined); verdict fail against 95 %; runtime 71.5 s under parallel load; ranges and seed shown |
| `robust_collision_demo.yaml` cell x = 0 after robustness | Robustness shows failed while the nominal path stays feasible |
| `path_seam.yaml` dense check | 1 of 1 feasible placement tested; 3 → 9 waypoints; max joint step 2.86°; tool deviation 0.209 mm / 0.000°; verdict pass |
| Error handling | Empty base input shows `"x" needs a number`; 1000 trials shows the limit error and is not reduced; body over 32 KiB gives HTTP 413; bad JSON gives HTTP 400 |
| Narrow viewport (420 px) | `scrollWidth` 420, overflow 0; result card 392 px |

CLI and API parity. The CLI was run with `--out results/v1_cli`, and its JSON
exports were compared candidate by candidate with the API grid stream (same
scenario, same seed, same settings). Failure objects were compared by waypoint
index and reason; the API adds an explanation string. `max_joint_step_deg` was
compared to four decimals after matching the API rounding to the CLI export
(a rounding difference found by this check: previously 3 decimals).

| Scenario | Candidates CLI / API | Feasible CLI / API | Result |
| --- | --- | --- | --- |
| `welding_seam.yaml` | 3 / 3 | 2 / 2 | match |
| `welding_orientation_failure.yaml` | 2 / 2 | 1 / 1 | match |
| `collision_seam.yaml` | 1 / 1 | 1 / 1 | match |
| `robust_collision_demo.yaml` grid | 3 / 3 | 1 / 1 | match |

Full robustness parity for `robust_collision_demo.yaml`, 100 trials, seed
20261216, collision enabled, one feasible placement:

| Value | CLI | API |
| --- | --- | --- |
| Successes | 61 / 100 | 61 / 100 |
| Success rate | 61.0 % | 61.0 % |
| 95 % Wilson interval | 51.203 %–69.9831 % | 51.203 %–69.9831 % |
| Failure categories | 39 `collision_failure` | 39 `collision_failure` |
| Collision samples (refined) | 2079 (1530) | 2079 (1530) |
| Verdict against 95 % | fail | fail |
| Runtime | 365.7 s | 303.1 s |

Clean-clone install on the same day: a local clone of `feature/v1-product` in
a new folder, a new virtual environment and `pip install -e ".[dev]"`
installed; the CLI exited 0 on `welding_orientation_failure.yaml`; the web
server returned `/api/health` with `status: ok` and 8 scenarios, and HTTP 200
for the page and `/api/scenarios`.

Screenshots are stored in `docs/screenshots/v1/`: `01-welding-grid.png`,
`02-orientation-failure.png`, `03-collision-seam.png`, `04-robustness.png`,
`05-dense-validation.png`, `06-narrow-viewport.png` and the evidence figure
`07-fk-ik-validation.png` (drawn from `results/kinematics_validation.json`, not
a browser screenshot).

Screenshots 01 to 06 were refreshed on 18 December 2026 from the real page at
commit `474d228` at 1440 px (420 px for the narrow view). The fresh
`robust_collision_demo.yaml` robustness capture with 20 trials, seed 20261216
and collision on again showed 13 of 20 successes (65.0%), 95% Wilson interval
43.3%–81.9%, 7 `collision_failure` trials and 477 samples (360 refined). In
that run the page reported 59.24 s; the earlier row above recorded 71.5 s
under parallel load. Different wall times do not change the trial results.

These numbers are from one machine, one robot and synthetic scenarios. They
are evidence for this implementation, not a guarantee for a real cell.

## 12. Independent FK, Jacobian and IK validation (December 2026)

Reference: `roboticstoolbox-python` 1.5.0 (spatialmath 1.1.19, xacrodoc
2.0.2) in a separate environment: Windows, Python 3.13.5, numpy 2.5.5,
scipy 1.18.1, PyYAML 6.0.5. The project environment remains Python 3.11.9
with the runtime dependencies in `requirements.txt`. The reference model is
independently expanded by xacrodoc and loaded by Robotics Toolbox; mesh,
visual and inertial elements are stripped because visual meshes are absent
and do not affect the chain. Joint limits match exactly (difference 0.0).
The full report is `docs/FK_IK_VALIDATION.md`.

```bash
PYTHONPATH=. "$LOCALAPPDATA/Temp/wcf-rtb-venv/Scripts/python" \
    scripts/kinematics_validation.py --json results/kinematics_validation.json
```

Seed 20261218. Tolerances: FK position 1e-9 m, FK orientation 1e-9 rad,
Jacobian 1e-6 absolute against central differences, IK 1e-6 m and 1e-6 rad.

| Part | Dataset | Result |
| --- | ---: | --- |
| FK | 746 configurations: home, reference, 400 random, 60 near limits, 84 joint combinations, 120 TCP frames, 80 base frames | Max position error 5.579e-16 m; max orientation error 3.721e-16 rad; mean 9.483e-17 m / 1.042e-16 rad |
| Jacobian | 58 configurations: random, near limits, near singular, TCP and base frames | Max linear error 3.281e-10; max angular error 2.039e-10 at step 1e-6 rad |
| Jacobian step study | 4 fixed configurations, steps 1e-5 to 1e-8 rad | Max error 5.583e-11 at 1e-5, 2.185e-10 at 1e-6, 3.395e-9 at 1e-7, 2.695e-8 at 1e-8; truncation/round-off trade-off as expected |
| IK reachable targets | 86 targets generated by reference FK: home, reference, 30 random, 15 full range, 12 near limits, 15 near singular, 12 TCP frames | 83 success (96.5%); 3 failed searches, all near singular; 0 joint-limit violations; max target residual 9.954e-7 m / 9.934e-7 rad; reference FK confirms every success |
| IK unreachable targets | 3 positions beyond the triangle-inequality bound 1.6272927823831849 m | 3 failed, all proven unreachable by the bound; 0 successes outside the bound |
| IK seed study | 20 targets, one restart | centre 19/20, generating q 20/20, random starts 12/20 and 12/20 |
| Near-singular failures | 3 targets, condition numbers 4.45e4 to 4.32e16 | 2 solved with 20 restarts; 1 wrist-singular target converges slowly under damping 1e-3; all 3 solved when started at generating q_true |

All eight report checks passed and the script exit code was 0. No engine
code was changed and no tolerance was loosened. The optional comparison
tests (`tests/test_kinematics_oracle.py`) pass in the oracle environment and
skip in the normal project environment.

Evidence figure: `docs/screenshots/v1/07-fk-ik-validation.png`, drawn from
`results/kinematics_validation.json` (worst error against acceptance limit
and IK outcomes). The collision validation method and limits are in
`docs/COLLISION_VALIDATION.md`.
