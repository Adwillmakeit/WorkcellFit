# Engineering benchmarks

This file records what WorkcellFit measured, with the settings to repeat it. It
is not a feature checklist; `STATUS.md` is that. Each record states the commit,
the machine, the scenario, the number of candidates, the outcome, the runtime
and the sampling.

A benchmark shows what the code did on one machine. It is not a guarantee for
another cell, robot or computer. Collision results are sampled, never
continuous.

**Commit:** `87c697d` plus the uncommitted collision-validation change set.
Re-run and replace the hash after that change set is committed, so a record
always points at a saved tree.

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
- Monte Carlo robustness over base and part pose error.
- One outcome label set shared by the grid, the JSON/CSV export and the page:
  `feasible`, `kinematic_failure`, `collision_failure`, `unevaluated`.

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

The failure categories in the whole engine are the four outcome labels plus
the failure reasons `unreachable`, `joint_limit`, `collision` and
`discontinuous`. These five example scenarios have no failures; the failure
paths are exercised by the unit tests and by the demonstrations below.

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

## 6. Grid and page: manually observed

These two results were made by hand in Chromium on commit `9746467` plus the
uncommitted change set. They were **not** produced by an automated benchmark,
and there is no script that reproduces them exactly.

| Observation | Result | Date |
| --- | --- | --- |
| 2 by 2 base grid, 3 yaw values, collision on with a 600 x 600 x 300 mm box at z = 650 mm | 5 of 12 feasible; 3 collision failures; 4 kinematic failures; all four grid colours shown. Selecting a collision cell listed the per-yaw outcome and "upper arm hits table". | 13 Dec 2026 |
| 1 base, 5 waypoints, 8 spin samples, adaptive path step 0.050 rad, 60 mm box at x = -332, y = -119, z = 750 mm | Outcome `collision_failure`; detail "wrist 3 hits table between waypoints 1 and 2"; 20 path samples, 12 from refinement; closest 0.0 mm; page time 1.9 s. | 13 Dec 2026 |

The second row is the improved sampling shown in the existing page. The API
returned the same data, so the label is not a separate drawing.

## 7. Known limitations

- Every collision result is sampled. A thin obstacle can sit between two
  checked states. Adaptive refinement reduces this risk; it does not remove it.
- Robot links are convex hulls and fixtures are boxes. Clearance is a
  distance to those simplified bodies.
- `max_samples` caps the interior states per segment. When the cap is hit, the
  step is coarser than `resolution`; refinement spends the remaining budget
  only near collisions or low clearance.
- Adaptive refinement adds runtime. The demo shows about 50% more time than
  the coarse pass for a 0.15 s gain in detection in that case.
- Robustness is kinematic only and does not include collision in the example
  scenarios. The interval is approximate.
- The web layer checks collision at each solved waypoint and between
  consecutive solved waypoints. It does not run the full layered path search.
- The collision *arithmetic* is cross-checked against Python-FCL and against
  analytic formulas. The hull approximation, the URDF data and the kinematics
  are not validated by that cross-check.
- There is still no independent FK/IK oracle and no CI run, because no remote
  exists.
- These numbers are for one robot, one machine and synthetic geometry. They
  are not an industrial validation and not a safety claim.

## 8. What is not measured

- Clearance accuracy against real CAD meshes, as opposed to convex hulls of
  those meshes.
- Detection probability of adaptive sampling over many random obstacles.
- Runtime on a larger grid with collision on (the largest measured grid above
  is 12 placements, by hand).
- Robustness with collision enabled.
- Penetration depth. WorkcellFit reports zero for every overlap; FCL's
  negative depth is clamped away on purpose.
