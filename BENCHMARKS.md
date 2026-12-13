# Engineering benchmarks

This file records what WorkcellFit measured, with the settings to repeat it. It
is not a feature checklist; `STATUS.md` is that. Each record states the commit,
the machine, the scenario, the number of candidates, the outcome, the runtime
and the sampling.

A benchmark shows what the code did on one machine. It is not a guarantee for
another cell, robot or computer. Collision results are sampled, never
continuous.

**Commit:** `9746467` (the last commit) plus the uncommitted adaptive-collision
change set. Re-run and replace the hash after that change set is committed, so
a record always points at a saved tree.

**Environment:** Windows 11, Git Bash, Python 3.11.9, numpy 2.4.6, scipy
1.17.1, PyYAML 6.0.4, pytest 9.2.0. Runtimes include Python start-up. A rerun
can differ by a few percent.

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
| `straight_seam.yaml` | `9746467` + uncommitted | 6 | 6 | 0 | none | 2.79 s | no collision, no path stage |
| `collision_seam.yaml` | `9746467` + uncommitted | 1 | 1 | 0 | none | 6.73 s | adaptive path collision, 9 states |
| `path_seam.yaml` | `9746467` + uncommitted | 1 | 1 | 0 | none | 4.22 s | dense factor 4 passed |
| `robust_path_seam.yaml` | `9746467` + uncommitted | 1 | 1 | 0 | none | 4.77 s | 5 robustness trials |
| `robust_compare.yaml` | `9746467` + uncommitted | 3 | 3 | 0 | none | 5.24 s | 3 trials on 3 placements |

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

Run (commit `9746467` plus the uncommitted change set):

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

## 4. Grid and page: manually observed

These two results were made by hand in Chromium on commit `9746467` plus the
uncommitted change set. They were **not** produced by an automated benchmark,
and there is no script that reproduces them exactly.

| Observation | Result | Date |
| --- | --- | --- |
| 2 by 2 base grid, 3 yaw values, collision on with a 600 x 600 x 300 mm box at z = 650 mm | 5 of 12 feasible; 3 collision failures; 4 kinematic failures; all four grid colours shown. Selecting a collision cell listed the per-yaw outcome and "upper arm hits table". | 13 Dec 2026 |
| 1 base, 5 waypoints, 8 spin samples, adaptive path step 0.050 rad, 60 mm box at x = -332, y = -119, z = 750 mm | Outcome `collision_failure`; detail "wrist 3 hits table between waypoints 1 and 2"; 20 path samples, 12 from refinement; closest 0.0 mm; page time 1.9 s. | 13 Dec 2026 |

The second row is the improved sampling shown in the existing page. The API
returned the same data, so the label is not a separate drawing.

## 5. Known limitations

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
- There is still no independent FK/IK oracle and no CI run, because no remote
  exists. No benchmark here is a third-party cross-check.
- These numbers are for one robot, one machine and synthetic geometry. They
  are not an industrial validation and not a safety claim.

## 6. What is not measured

- Accuracy against RoboDK, MoveIt or another independent collision engine.
- Clearance accuracy against real CAD meshes.
- Detection probability of adaptive sampling over many random obstacles.
- Runtime on a larger grid with collision on (the largest measured grid above
  is 12 placements, by hand).
- Robustness with collision enabled.
