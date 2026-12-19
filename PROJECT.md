# WorkcellFit: Robot Reachability and Base-Placement Tool for Welding Cells

*Project plan and technical design. Prepared December 2026.*

> **Status note (December 2026).** Sections 1–15 are the original plan and
design record; they are kept for context. Implemented features, current limits
and verification evidence are in `STATUS.md`, `BENCHMARKS.md`,
`docs/FK_IK_VALIDATION.md` and `docs/COLLISION_VALIDATION.md`. Section 16 holds
the locked decisions and is authoritative where it differs from an earlier
section: the shipped interface is the v1 browser application (section 16.16),
not the original 3D viewer; the runtime supports the UR10e only; reachability
maps and the placement optimizer are not implemented.

## 1. Summary

WorkcellFit is a Python engine, with a thin interactive 3D viewer, that answers one engineering question:

> Given a part with a weld seam, some fixtures, and a catalog of industrial robots with real kinematics, **where can each robot be mounted so that the entire seam is reachable, collision-free, and robust to installation error, and how do the options trade off?**

The project is deliberately narrow. It replaces the broader "Workspace Robot Optimization and Decision Support System" idea (cost models, ML suitability prediction, energy, multi-robot throughput) with a smaller system that has real engineering depth: kinematics, path-continuous inverse kinematics, collision checking, optimization, uncertainty, and independent validation.

**Split of effort:** about 80% engine and validation, about 20% visualization.

**Target outcome after roughly 20 weeks of part-time work:**

- An open-source Python library with a command-line interface and a scenario file format.
- A benchmark of 10 to 20 scenarios, validated against manufacturer datasheets and an independent tool (RoboDK or MoveIt).
- A small interactive 3D viewer for demos.
- A short technical report suitable for a portfolio, and possibly a workshop paper.

Locked technical decisions taken so far are recorded in Section 16. Where that section contradicts anything earlier in this document, Section 16 is authoritative.

## 2. Problem Statement

### 2.1 The core question

For a fixed-base industrial arm performing a continuous process (welding, gluing, deburring, inspection), the base pose determines whether the whole path is feasible. A pose that reaches every point individually may still fail because:

- the arm has to flip configuration (for example elbow up to elbow down) midway through the seam,
- a wrist singularity occurs near a seam point,
- a joint limit is hit,
- the robot or tool collides with a fixture or the part,
- the placement is feasible only at an exact position that real installation cannot guarantee.

In practice this is still solved largely by iterative testing and engineering intuition inside expensive simulation tools.

### 2.2 Formal statement

**Inputs**

- Robot model R: URDF-based kinematic chain, joint limits, link geometry, payload and reach from the datasheet.
- Tool model: tool-center-point (TCP) offset and a collision shape.
- Part and fixtures: 3D geometry (primitives first, meshes later).
- Seam: an ordered list of target frames with process tolerances (work angle, travel angle, free rotation about the torch axis).
- Search space for the base pose: bounds on x, y, z, and yaw (and optionally tilt for ceiling or wall mounting).
- Uncertainty model: standard deviations for base-position and part-position error.

**Outputs**

- The set of feasible base poses for each robot.
- For each feasible pose: reach margin, minimum manipulability along the seam, joint-limit margin, collision clearance, and a robustness score.
- For each infeasible candidate: which seam points fail and why (unreachable, singular, joint limit, collision, discontinuity).
- A Pareto set of trade-offs (for example robustness against footprint against dexterity).

## 3. Why This Is Worth Building

### 3.1 Existing tools and where this fits

- **Siemens Process Simulate** advertises automatic robot placement and reach testing and cycle-time and energy optimization, and its advanced tier adds weld-specific approach-angle optimization. It is a mature, expensive, CAD-centred platform.
- **RoboDK** provides reachability analysis, swept-volume generation, and cycle-time estimation as add-ins, with a large robot library. It is strong for simulation and offline programming.
- **Visual Components** targets cell layout, material flow, and offline programming.
- **Reuleaux** (open source, ROS-Industrial) builds voxelized reachability maps from URDFs and finds base placements, mainly aimed at mobile manipulation.
- **Research:** capability maps (Zacharias et al.), inverse reachability maps, a compact 4D reachability map (RM4D), multi-objective base placement for coverage tasks, and particle-swarm placement with a robustness criterion for a Fanuc CRX collaborative robot.

The common thread is that these tools assume a detailed cell model and an already-chosen robot, or they target mobile manipulators rather than fixed welding cells.

### 3.2 Positioning

WorkcellFit does not try to out-simulate RoboDK or Process Simulate. Its angle is a lightweight, scriptable, explainable **screening** tool that:

1. works from sparse inputs,
2. reports constraint-level reasons for failure,
3. quantifies robustness to installation error,
4. is open, reproducible, and benchmarked.

### 3.3 What you gain

The project exercises skills that transfer across robotics, automation, and software roles: spatial mathematics, kinematics, numerical methods, geometric computation, optimization, uncertainty analysis, testing, and validation. It is not locked to automotive. The same engine handles painting, gluing, deburring, inspection, and any path-following task.

## 4. Scope

### 4.1 In scope

- 3 to 5 articulated robots (for example one UR cobot, one small and one mid-size Fanuc, ABB, or KUKA arm), loaded from URDFs.
- Forward and inverse kinematics, validated.
- Reachability maps and inverse-map base search.
- Seam tasks with orientation tolerance and path continuity.
- 3D collision checking (links, tool, fixtures, part).
- Placement search: grid baseline, then an evolutionary or swarm optimizer for comparison.
- Robustness analysis by Monte Carlo.
- Failure explanations.
- Scenario files, CLI, tests, benchmark.
- A minimal interactive viewer.

### 4.2 Out of scope (list as future work)

- ML suitability prediction and general ML-based performance prediction.
- Total cost of ownership, energy, and maintenance modelling.
- Throughput and discrete-event production simulation.
- Multi-robot task allocation and time-space interference.
- Full motion planning, dynamics, and real cycle-time estimation.
- Safety certification claims (ISO 10218, ISO/TS 15066).
- Web application features such as user accounts and a database.

## 5. System Architecture

### 5.1 Modules

The table below is the target design, not a list of what exists today.
`STATUS.md` is the authoritative feature table. The code has `robots`,
`kinematics`, `tasks`, `processes`, `pathik`, `placement`, `robustness`,
`validation`, `scenario`, `cli`, `export`, `collision` and `web`. The modules
`reachability`, `scoring`, `explain` and `io` are not built.

| Module | Responsibility |
| --- | --- |
| `robots` | Load URDFs and datasheet metadata; expose kinematic chain, joint limits, link geometry, TCP |
| `kinematics` | Forward kinematics, Jacobian, analytic IK where available, numerical IK fallback, manipulability |
| `reachability` | Voxelized capability map per robot; forward and inverse queries; cached to disk |
| `tasks` | Seam representation, candidate target frames, free-spin sampling |
| `processes` | Small process-constraint interface; welding work-angle and travel-angle constraints |
| `pathik` | Path-continuous IK (layered graph and dynamic programming) |
| `collision` | Own GJK over convex hulls and box obstacles; robot-versus-environment, tool-versus-part and self-collision checks; sampled path checks and clearance |
| `placement` | Candidate generation, filtering, grid search, optimizer wrappers |
| `robustness` | Perturbation sampling and feasibility-probability estimation |
| `scoring` | Metrics, Pareto filtering, ranking |
| `explain` | Per-point failure reasons and suggested fixes |
| `io` | Scenario parsing, result export (JSON and CSV), report generation |
| `viewer` | Static or lightly served 3D visualization of results |

### 5.2 Data flow

1. Load scenario and robot.
2. Load or build the reachability map for that robot.
3. Generate candidate base poses and filter them with the map.
4. For survivors, run path-continuous IK along the seam with collision checks.
5. Compute metrics, run the robustness analysis, and filter to a Pareto set.
6. Export results and explanations; optionally open the viewer.

### 5.3 Technology

- **Language and approved dependencies:** Python 3.11. The whole approved set is `numpy`, `scipy`, `pytest`, `pyyaml`, `matplotlib`, `pybullet`. Nothing else is installed without approval (Section 16.1), so the engine must be expressible in these.
- **Kinematics:** forward kinematics, the geometric Jacobian, and inverse kinematics are implemented in this repository on top of NumPy and SciPy. No kinematics library is a runtime dependency; owning the numerics is a learning goal and a correctness goal, since we validate it ourselves.
- **IK numerics:** analytic solutions where the arm allows them (Pieper for a 6R arm with a spherical wrist), damped least squares with multiple restarts as the general fallback, all written here. SciPy supplies linear algebra and least-squares building blocks, not the solver policy.
- **Test oracle:** `roboticstoolbox-python` is used inside tests only, to cross-check our FK and IK against an independent implementation. It is a test-only extra and must never be imported by engine modules.
- **Collision:** implemented in this repository without PyBullet (Section 16.4). Link meshes become convex hulls and fixtures are boxes; GJK gives the distance. PyBullet remains an optional extra and is not installed, so it is not used.
- **Optimization:** written here as well — the exhaustive grid baseline first, then CMA-ES or particle swarm implemented in-repository and compared against it on evaluation count. No optimizer package is pulled in for this.
- **Data:** YAML scenarios (`pyyaml`), JSON and CSV results, and NumPy `.npz` caches for reachability maps. No database, and no Parquet until an approved dependency provides it.
- **Viewer and figures:** `matplotlib` for static figures, and a small static HTML/JS page that loads the exported results JSON so the demo needs no backend. Any third-party JS library or optional live-server wrapper is proposed and approved before use, not assumed.
- **Quality:** `pytest` for unit and validation tests, type hints throughout, continuous integration on GitHub running the test suite.
- **Hardware:** an i5 laptop with 8 GB RAM is sufficient because the expensive step (map construction) is done once per robot and cached.

### 5.4 Example scenario file

```yaml
name: l_seam_on_plate
robot: ur10e
tool:
  tcp_offset_m: [0.0, 0.0, 0.25]
  collision: capsule
  radius_m: 0.03
  length_m: 0.25
part:
  mesh: parts/plate_300x200.stl
  pose: {xyz: [0.8, 0.0, 0.9], rpy_deg: [0, 0, 0]}
fixtures:
  - type: box
    size_m: [0.4, 0.3, 0.1]
    pose: {xyz: [0.8, 0.0, 0.8], rpy_deg: [0, 0, 0]}
seam:
  waypoints_m:            # ordered, in part frame
    - [0.00, 0.00, 0.00]
    - [0.20, 0.00, 0.00]
    - [0.20, 0.15, 0.00]
  spacing_m: 0.005
  work_angle_deg: {nominal: 45, tol: 10}
  travel_angle_deg: {nominal: 10, tol: 10}
  free_spin_about_torch_axis: true
search:
  x_m: [-1.2, 0.2]
  y_m: [-0.8, 0.8]
  z_m: [0.0, 0.0]
  yaw_deg: [-180, 180]
  step_m: 0.05
  step_yaw_deg: 15
uncertainty:
  base_pos_sigma_mm: 5
  base_yaw_sigma_deg: 0.5
  part_pos_sigma_mm: 3
  samples: 500
```

## 6. Technical Design

### 6.1 Robot models and kinematics

Load URDFs from ROS-Industrial support packages (Universal Robots, KUKA, Fanuc, ABB, Motoman). Cross-check joint limits, reach, and payload against manufacturer datasheets, since community URDFs can be approximate.

- **Forward kinematics:** product of transforms along the chain.
- **Jacobian:** geometric Jacobian for velocity mapping and singularity analysis.
- **Inverse kinematics:** analytic where the geometry allows (a 6R arm with a spherical wrist has closed-form solutions via Pieper's approach); otherwise damped least squares with multiple random restarts to enumerate configuration branches.
- **Dexterity:** Yoshikawa manipulability, condition number of the Jacobian, and distance to joint limits.
- **Self-test:** IK round trip (FK of IK solutions reproduces the target within 1e-6) on thousands of random targets.

### 6.2 Seam task model

A welding torch is rotationally symmetric about its axis, so the process does not care about spin about that axis. A 6-axis robot therefore has a redundant degree of freedom on a 5-DOF task. Each waypoint becomes a set of acceptable frames:

- position fixed on the seam,
- torch axis within the work-angle and travel-angle tolerances,
- spin about the torch axis free (sampled, for example every 10 to 15 degrees).

This is what makes the problem richer than point reachability and is the technical heart of the project. The implemented welding version uses a sampled rectangular work/travel angle window; its exact frame conventions are in Section 16.15.

### 6.3 Path-continuous IK

Per-point reachability is not enough. Build a layered graph:

1. Sample waypoints along the seam (for example every 5 mm).
2. At each waypoint, enumerate candidate frames (tolerance samples times spin samples) and all IK solutions for each. Discard solutions that violate joint limits or collide.
3. Connect solutions between consecutive waypoints with edges weighted by joint-space distance, and forbid edges whose joint jump exceeds a threshold (this prevents configuration flips).
4. Find the minimum-cost path through the layers with dynamic programming (Viterbi style).
5. If no path exists, the base pose fails; record the layer where the graph broke and why.

The cost can also include a manipulability penalty so that the chosen path stays away from singularities.

### 6.4 Reachability maps and base search

- **Map construction:** voxelize the space around the robot; sample poses per voxel; run IK; store reachability and quality (manipulability) per voxel and per orientation bin.
- **Inverse query:** for a world-frame seam waypoint, the set of base poses that can reach it is the inverted set of robot-frame poses. Intersecting these across waypoints gives a coarse feasible region.
- **Use:** the map is a fast pre-filter. Final feasibility is always confirmed with the full path-continuous IK and collision check, so map resolution errors cannot produce false positives.
- **Candidates:** a regular grid over (x, y, yaw) first; this is cheap and a strong baseline.

### 6.5 Collision checking

Use convex hulls for robot links and boxes for fixtures, with GJK for distance; this is implemented in `collision/` and needs no new package (Section 16.4). Check robot-versus-environment, tool-versus-part (allowing intended contact at the seam), and self-collision. Report minimum clearance, not just a boolean. A path is checked at waypoints and at sampled states between them; the result is sampled, not a continuous guarantee.

### 6.6 Optimization

- **Baseline:** exhaustive grid with the reachability pre-filter.
- **Comparison:** CMA-ES or particle-swarm search on the continuous base pose, with infeasibility handled by penalty or constraint.
- **Multi-objective:** NSGA-II over robustness, footprint or distance-from-part, and minimum manipulability. Present the Pareto set, not a single score.
- **Research question for the report:** how much does the optimizer improve on the grid, and at what cost in evaluations?

### 6.7 Scoring metrics

| Metric | Meaning |
| --- | --- |
| Reach margin | Smallest fraction of maximum reach used along the seam |
| Min manipulability | Lowest Yoshikawa value along the chosen path |
| Joint-limit margin | Smallest normalized distance to any joint limit |
| Collision clearance | Smallest distance between robot or tool and obstacles |
| Robustness | Fraction of perturbed samples that remain feasible |
| Tolerated error | Largest base offset that keeps feasibility above a threshold |
| Footprint proxy | Base distance from the part or cell reference |

### 6.8 Robustness analysis

Real bases are not installed exactly and parts are not positioned exactly. For each shortlisted placement:

1. Sample perturbations of base pose and part pose from the uncertainty model.
2. Re-run the feasibility check (use the cached map and a reduced seam sampling for speed).
3. Report the feasibility fraction and a tolerated-error radius.

This turns binary reachable-or-not into a margin-aware recommendation, which is closer to how engineers actually reason.

### 6.9 Explanations

Each failure is categorized (unreachable, singularity, joint limit, collision, discontinuity) and located (which waypoint range). Where possible, suggest the nearest fix, for example "moving the base 0.25 m toward +x removes the collision at waypoints 40 to 52 but pushes waypoint 118 beyond reach." Explanations are generated from the diagnostics the engine already computes, not from ML.

## 7. Mathematics and Concepts to Learn

| Topic | Why it is needed |
| --- | --- |
| Rotation matrices, quaternions, SE(3) transforms | Every pose, frame, and tolerance |
| DH parameters or product of exponentials | Describing the kinematic chain |
| Manipulator Jacobian | Velocity mapping, singularities, manipulability |
| Numerical IK (Newton, damped least squares) | General IK and branch enumeration |
| Pieper's criterion and analytic IK | Fast, exhaustive solutions for common arms |
| Singularities and configuration branches | Understanding path discontinuities |
| Dynamic programming | Path-continuous IK |
| Bounding volumes, GJK, broad and narrow phase | Understanding collision libraries |
| Constrained and evolutionary optimization | Placement search |
| Multi-objective optimization, Pareto dominance | Trade-off analysis |
| Monte Carlo and basic statistics | Robustness estimation |

Suggested resources: Peter Corke's *Robotics, Vision and Control* and the Robotics Toolbox documentation; Lynch and Park's *Modern Robotics* (and its free lectures); the Reuleaux and RM4D papers for reachability; Deb's NSGA-II paper and Hansen's CMA-ES tutorial for optimization and Pareto filtering, both of which are implemented in-repo rather than imported (Section 5.3).

## 8. Data Sources

- **Kinematics and meshes:** ROS-Industrial support packages (Universal Robots, KUKA, Fanuc, ABB, Motoman). Check licenses for meshes.
- **Specifications:** manufacturer datasheets for payload, reach, repeatability, axis ranges, and working-envelope diagrams.
- **Reach ground truth:** the published working-range drawings in datasheets.
- **Scenarios:** parameterized and generated by you, and described as synthetic. Do not present them as real factory data.
- **Prices (only if you add cost later):** treat as assumptions with ranges and label the source of each figure.

## 9. Validation Plan

Validation is what separates this from a toy. Plan it as a first-class deliverable.

Status (December 2026): item 1 is implemented for the UR10e, with independent
FK/Jacobian/IK validation in `docs/FK_IK_VALIDATION.md` and collision
arithmetic validation in `docs/COLLISION_VALIDATION.md`. Item 2 has a UR10e
datasheet check. Items 3 to 7 remain future work; `STATUS.md` is authoritative.

1. **Kinematic correctness:** IK round-trip tests; FK against a reference library; unit tests for transforms.
2. **Datasheet check:** computed envelope against the manufacturer reach diagram; target agreement within a few percent of stated reach.
3. **Cross-tool agreement:** run identical scenes in RoboDK (via its API) or MoveIt and compare per-pose reachability and per-seam feasibility. Check licensing and trial terms before relying on RoboDK or any commercial tool.
4. **Literature reproduction:** reproduce a reachability-map result from Reuleaux or a base-placement paper on a comparable robot.
5. **Self-consistency:** any placement reported as feasible must pass a dense independent check, and perturbations within the claimed tolerated error must remain feasible. Collision results are samples at the stated settings, not a proof.
6. **Benchmark suite (10 to 20 scenarios):** flat plate with a straight seam, L-shaped seam, circular seam, box edges, tube-to-plate, each with and without obstacles, run on at least two robots.
7. **Expert review:** a short case study reviewed by a robotics professor or an automation engineer.

Report agreement as numbers (for example percent of candidate poses where the tools agree) and discuss every disagreement honestly.

## 10. The Viewer (the 20%)

Superseded by section 16.16: the shipped interface is the v1 scenario-driven
browser application (plan view, result cards, robustness and dense checks),
not a 3D viewer. The original viewer design is kept below for context.

Keep it small and useful for demos and debugging:

- Robot, part, seam, and fixtures in 3D.
- A heatmap of base positions colored by score.
- Click or slider to choose a base pose and animate the robot along the seam; points that fail are highlighted with the reason.
- A table of the Pareto set.

Implement it as a static page that loads exported JSON, so it needs no backend and adds no dependency. A live-server wrapper is out of scope: if one is ever wanted, it is proposed and approved first, like any other package.

## 11. Roadmap

| Weeks | Focus | Exit criteria |
| --- | --- | --- |
| 1 to 4 | Foundations: transforms, FK, Jacobian, IK for one 6R arm | IK round-trip tests pass; computed envelope matches the datasheet |
| 5 to 8 | Reachability map, base search, collision, scenario format | CLI runs a scenario and returns feasible base poses |
| 9 to 12 | Seam model, tolerance and free spin, path-continuous IK, scoring, explanations | Straight and L-shaped seams solved; failures explained |
| 13 to 16 | Robustness, second and third robot, optimizer comparison, benchmark versus RoboDK or MoveIt | Benchmark table with agreement numbers |
| 17 to 20 | Viewer, README, figures, report | Public repo, demo recording, written report |

If time runs short, cut extra robots and the optimizer comparison. Do not cut validation.

## 12. Risks and Mitigations

| Risk | Mitigation |
| --- | --- |
| IK appears correct but is wrong | Round-trip tests, datasheet check, and cross-tool comparison early |
| Path-continuous IK gets stuck in implementation detail | Start with one robot, a flat plate, and a straight seam |
| Collision work balloons | Use PyBullet or python-fcl; start with primitives |
| Process realism (cables, positioners, external axes) is missing | State it as a limitation; the tool is a screening aid |
| Over-claiming feasibility | Use conservative margins and report uncertainty; never present output as certified |
| Scope creep, especially UI work | Fix the viewer to a small spec and do it last |
| No commercial software access | Use datasheets, MoveIt, and the literature as validators |

## 13. Resume and Portfolio

### 13.1 Example bullets (fill in measured numbers only)

- Built a Python engine for robot base placement in welding cells, using orientation-tolerant, path-continuous inverse kinematics and 3D collision checking across multiple industrial arms loaded from URDFs.
- Implemented a Monte Carlo robustness metric for installation and part-position error and compared grid search with CMA-ES for placement optimization.
- Validated reachability results against manufacturer datasheets and an independent simulator on N benchmark scenarios (X% agreement).
- Released an open-source library with CLI, scenario format, tests, and an interactive 3D viewer.

### 13.2 README outline

1. One-paragraph problem statement and a hero figure.
2. Quick start (install, run an example).
3. Scenario format.
4. How it works (short version of Section 6).
5. Validation results and limitations.
6. Roadmap and citations.

### 13.3 Possible paper angle

A workshop or student-symposium paper could present the open benchmark and the evaluation of placement optimizers on path-following tasks, with a robustness analysis. Be honest about novelty relative to existing reachability and base-placement work, and cite it.

## 14. Future Work

- Learned reachability surrogate (neural capability map) trained on engine output, evaluated for speed versus accuracy and failure modes. This is the most defensible place to add ML.
- Multi-robot configurations with task allocation and time-space interference.
- External axes and positioners as extra optimization variables.
- Motion planning and realistic cycle-time estimation validated against simulators.
- Cost and lifecycle modelling with clearly labelled assumptions.
- Export to RoboDK or ROS 2 for downstream simulation.

## 15. First-Week Checklist

1. Create the repository, virtual environment, and a basic test setup.
2. Load a UR5 or UR10e URDF and compute FK.
3. Sample random joint angles within limits and plot the end-effector points.
4. Compare the envelope radius with the datasheet reach.
5. Write the first unit tests (transform composition, FK of a known pose).
6. Skim the Reuleaux paper and the RM4D abstract to see how reachability maps are structured.

If the datasheet check works within the first week or two, the rest of the plan is realistic for your level.

## 16. Decisions

Locked choices, recorded December 2026. Where this section conflicts with earlier text, this section wins.

### 16.1 Stack

- **Python 3.11.**
- **Dependencies:** `numpy`, `scipy`, `pytest`, `pyyaml`, `matplotlib`, `pybullet`. Nothing else is added without asking first. `pytest` and the approved `ruff` are development tools in the `dev` extra; `matplotlib`, `pybullet` and the test oracle are extras (Section 16.14).
- **Forward kinematics, Jacobian and inverse kinematics are our own code.** Learning the numerics is an explicit goal; these are not outsourced to a library.
- **`roboticstoolbox-python` is a test-only oracle.** It is imported by tests to cross-check our FK/IK results and must not be used by the engine.
- **Collision checking uses PyBullet.** If PyBullet fails to install on the target machine, stop and report the failure before falling back to `python-fcl` or `trimesh`. PyBullet is an optional extra, not a required dependency (Section 16.5).

### 16.2 Robots and data

- **One robot to start:** the UR10e.
- **URDF source:** the Universal Robots ROS-Industrial / ROS 2 description packages, stored under `data/robots/ur10e/`.
- **Provenance:** `data/robots/SOURCES.md` records, for every file, where it came from (repository, path, commit or version), its license, and the date it was fetched.
- **No silent downloads.** Anything fetched is announced first: what, and from where.
- **Later robots:** one Fanuc and one ABB or KUKA arm, from ROS-Industrial packages, added only after the UR10e pipeline is validated.

### 16.3 Feasibility and quality thresholds

All of these are scenario-file settings, not constants. Defaults:

```yaml
criteria:
  required_waypoint_pass_rate: 1.0   # 100% of seam waypoints must pass
  joint_limit_margin: 0.05           # 5% of each joint's range

robustness:
  required_success_rate: 0.95        # acceptance rule, not a guarantee
```

These keys are the ones the loader accepts today. The 10 mm clearance and the
tolerated-error radius are targets: no module reads them yet. Unknown keys are
rejected (Section 16.4).

- **Feasible placement:** 100% of seam waypoints pass every check — reachable, within joint limits, collision-free, and joined by a continuous path. A single failing waypoint fails the placement.
- **Robust placement:** at least 95% of Monte Carlo samples remain feasible.
- **Tolerated error:** the largest base-offset radius at which feasibility stays at or above 95%.
- **Minimum collision clearance:** 10 mm.
- **Joint-limit margin:** 5% of each joint's range.
- **Manipulability is reported, never used as a pass/fail gate.** It appears as a number (for example the minimum along the chosen path) in results and Pareto tables.

### 16.4 Collision screening is local and sampled

Decision taken December 2026, updated December 2026.

- **Status: implemented, not industrially validated.** `collision/` parses the
  link meshes, takes their convex hulls, represents fixtures as boxes, and
  uses an own GJK distance. PyBullet is still absent: no build tools are
  added, and `pybullet` stays an optional extra that the engine does not
  import.
- A path is checked at the waypoints and at joint-space samples between them.
  The step is configurable (`collision.resolution_rad`, default 0.10 rad).
  Adaptive mode refines intervals near a collision, near low clearance, or
  where the sample cap left a long step. The finest step is
  `min_resolution_rad` (default 0.01 rad), bounded by `max_refinements` and
  `max_samples`.
- This is **not** continuous collision detection. A thin obstacle can still
  sit between two checked states. Never write that a placement is
  collision-free or safe.
- Collision is now checked on the move between solved waypoints in the grid
  and page, so a waypoint that is clear can still fail on the segment before
  it. The report names the pair, the segment, the fractional position and the
  sample number.
- `scripts/path_collision_demo.py` shows a path that the old 0.10 rad uniform
  pass accepts and adaptive and finer sampling reject. The measured numbers
  are in `BENCHMARKS.md`.
- Export gains the sampling settings, the checked sample count, the refined
  count and the minimum clearance. `continuous_collision_guarantee` is listed
  under `not_checked`.

### 16.5 Web layer kept thin

Decision taken December 2026, extended December 2026.

- The local web viewer stays thin: no redesign and no new page. Its existing coloured base grid was extended to show collision outcomes, per-cell details and a metric overlay. The grid and the export read the same outcome labels from `placement/outcome.py`.
- The extended grid, outcome colours, cell details, the sampling line and
  adaptive path collision were observed in Chromium in December 2026; the
  two observations are listed in `BENCHMARKS.md`. The reset of the page state
  between two runs, after a failed run, is still reviewed but not tested.

### 16.6 Validation limitation

Recorded December 2026.

- The DH cross-check in `tests/test_ur10e.py` uses parameters from the same URDF data. It catches parser and transform errors, but it is not fully independent.
- The independent oracle is `roboticstoolbox-python`, an optional `oracle` extra. In December 2026 it was installed in a separate validation environment and used to compare FK, the Jacobian and IK with the UR10e model; method, results and limits are in section 16.17 and `docs/FK_IK_VALIDATION.md`. The oracle is never a runtime dependency.

### 16.7 Path continuity

Implemented December 2026.

- `workcellfit/pathik.py` checks a base pose with a layered graph and dynamic programming (plan 6.3). Each layer holds the IK solutions of every spin sample at one waypoint. An edge joins two solutions when no single joint turns more than `max_joint_jump_deg` between them; the edge cost is the joint-space distance.
- Failures keep the per-point reasons `unreachable` and `joint_limit`, and add `discontinuous` when both waypoints are reachable but no single motion joins them.
- Scenario settings: a `path:` block with `max_joint_jump_deg` (default 40) and `seeds_per_layer` (default 2). Without the block the CLI uses the faster per-point grid check and says so.
- The check is slower than the per-point check, because every waypoint is solved for several seeds and frames.
- Collisions are checked when a collision checker is supplied. The path check
  then samples the moves between waypoints; it is still a sample, not a
  guarantee.
- The free spin is sampled on a finite grid, so a missing path is not proof that no physical path exists (Section 16.9).

### 16.8 Working rhythm

- Sequential part-time work at roughly 8 to 10 hours per week, with no fixed deadline.
- The week ranges in the Section 11 roadmap are indicative guides, not commitments.
- The existing cut list still applies if time runs short: drop additional robots and the optimizer comparison first, never validation.

### 16.9 Free-spin sampling is discrete

Recorded December 2026.

- A waypoint is tested only at the spin frames that `Seam.frames` generates: `spin_samples` angles, spaced 360/`spin_samples` degrees. The default is 12, which is a 30 degree step.
- The spin samples are a search grid, not a process limit. The torch itself turns freely, so a path between two samples can exist even when no sample finds it.
- Measured with `scripts/spin_sensitivity.py` on the UR10e: a 3-waypoint straight seam, one base pose at the origin, a 40 degree jump limit and 2 restarts. "Step" is the largest joint change along the chosen path.

| spin samples | step, comfortable seam | runtime, s | step, near-reach seam | runtime, s |
| --- | --- | --- | --- | --- |
| 1 | 12.73 deg | 1.05 | no path | 0.38 |
| 2 | 10.96 deg | 0.16 | 26.59 deg | 1.19 |
| 4 | 10.96 deg | 0.30 | 26.59 deg | 2.36 |
| 12 | 10.96 deg | 0.88 | 26.59 deg | 6.59 |
| 36 | 10.96 deg | 2.56 | 26.59 deg | 20.84 |
| 72 | 10.96 deg | 5.20 | 26.59 deg | 41.65 |

- The spin count changes the answer. On the near-reach seam, one spin sample found no path, while two or more samples found a 26.59 degree path. On a 3 by 3 grid of base poses, 3 of 9 poses passed at one sample and 4 of 9 passed at two or more.
- On the comfortable seam, one sample still found a path, but with a larger step: 12.73 degrees against 10.96 degrees. On a 3 by 3 grid, 6 of 9 poses passed at one sample and 9 of 9 passed at two or more.
- The seam rows use 2 IK restarts; the grid rows use 1, which keeps the 9-pose grid runtime down. The script prints both settings, and a grid number must be read with that setting in mind.
- Runtime grows about linearly with the spin count: roughly 0.07 s for each extra spin sample per base pose on this machine. The 1.05 s at the first row includes one-off warm-up of the first IK call.
- The largest joint step stops improving once the grid is fine enough, here at two samples. More samples add runtime and graph nodes but do not change the chosen path.
- These numbers belong to this robot, seam and machine. They show that the resolution matters; they are not a general rule.
- Report a coarse result as "no path at this spin resolution". Never report it as "no feasible placement" or "no physical path".

### 16.10 Preliminary robustness

Implemented December 2026, extended with a configurable threshold and export.

- `workcellfit/robustness.py` moves the base pose and the part pose, then re-runs the path-continuous check. Each trial succeeds only when the whole path is feasible.
- Assumptions, stated so the numbers are not over-read: only the base and part poses move; each axis moves independently and uniformly between its low and high value; base offsets act in the base frame and part offsets in the part frame; a roll/pitch/yaw range is a box, not a 3D angular tolerance; the robot, tool and seam do not move.
- Scenario settings: a `robustness:` block with `trials`, `seed`, `required_success_rate`, `max_placements`, and optional `base:` and `part:` sections, each with `xyz_m` and `rpy_deg` lists of 3 `[low, high]` pairs. Defaults: 50 trials, seed from `run.seed`, required rate 0.95, one placement, zero ranges (no error at all). The block needs a `path:` block, because a trial is a path-continuous check.
- `seed` defaults to `run.seed`; `--seed` overrides both unless the file sets `robustness.seed` itself. Two independent streams come from the seed: one samples the offsets, one seeds the IK. The same scenario and seed give the same results.
- The required success rate is an acceptance rule, not a statistical guarantee. The report gives the observed rate and a 95% Wilson interval (Section 16.12). The interval is approximate. Five successful trials do not prove 95% reliability.
- `max_placements` bounds the comparison. The pool is the feasible grid poses; when the pool is larger than the cap, a seeded random sample is used, kept in grid order. Every tested pose gets the same offset sequence, so the rates differ by pose, not by sample. The default is 1, so the test is never exhaustive unless asked.
- The CLI prints the label "preliminary kinematic robustness only", the seed, trials, threshold, both ranges, one block per tested placement (pose, successes, failures, observed rate, verdict, failure reasons), the min and max observed rate, the total runtime, and the statistical note. With no feasible placement it prints that it skipped the test.
- The JSON gains a `robustness` block and the CSV set gains `<name>_robustness.csv`. Both carry the seed, trials, threshold, ranges, successes, failures, observed rate, verdict, failure reasons, runtime and the placement. The runtime is a measurement, so it is the one value that changes on a rerun; the results do not.
- Export lists `preliminary_robustness` under `checked` and `statistical_confidence` under `not_checked`.
- The report is not a manufacturing tolerance, a safety factor or a prediction of a real cell. No tolerance value is set by this project: the caller chooses the ranges.
- Collision is still not checked, so a trial can succeed through a fixture.

### 16.11 Dense continuity check

Implemented December 2026.

- Path continuity was decided only at the waypoints given to the solver, so a discontinuity between two waypoints could pass. `workcellfit/validation.py` addresses that: `densify` inserts `dense_factor - 1` intermediate waypoints on every seam segment, and the path-continuous check runs again on the denser seam with its own IK random stream.
- The dense run also measures the tool departure from the straight chord between two dense waypoints while the joints interpolate linearly at 25%, 50% and 75% of the segment. It reports the largest position error and the largest axis error. On a curved seam the chord is a local approximation.
- Scenario settings: a `validation:` block with `dense_factor` (2 to 20, default 2), `max_placements` (default 3) and optional `max_tool_deviation_m`. Without the last value the deviation is reported, not gated. The block needs a `path:` block.
- A placement passes only when the denser seam has a continuous path and, if a limit is set, the tool deviation stays under it. The rejection is labelled `path` or `tool_deviation`.
- The check is sampled. It reduces the chance of a missed discontinuity; it is not a proof, and collision is still not checked.
- Export: a `validation` block in the JSON, `scope` and `tested_all_feasible_placements` to state the coverage, and a `<name>_dense.csv` table. `dense_continuity` goes under `checked` only when at least one placement was tested, and under `not_checked` when none was. Untested feasible placements add `dense_continuity_for_untested_placements` to `not_checked`.

### 16.12 Confidence interval on the robustness rate

Implemented December 2026.

- The robustness report now gives a 95% Wilson score interval around the observed success rate, in addition to the observed rate and the verdict.
- The interval is approximate: it assumes independent trials, while all trials share one IK random stream and one offset sequence. It describes sampling noise only. It is not a guarantee that a real cell meets the threshold, and it does not include model error, collision or process effects.
- A confidence interval is now reported, so `statistical_guarantee` replaces `statistical_confidence` under `not_checked`.
- Export: `success_rate_interval` with `confidence`, `low` and `high` in the JSON, and `ci_low` and `ci_high` columns in the robustness CSV.

### 16.13 README

Added December 2026. `README.md` states what the tool does, what it checks, what it does not check, how to run it, the scenario format and the test command. It does not repeat the plan or claim results that were not measured.

### 16.14 Development environment

Added December 2026.

- `AGENTS.md` is the entry point for a new contributor or an AI session: architecture, commands, conventions, test rules and limits. `STATUS.md` is the only detailed feature table. README links to it.
- Every feature has one state: implemented, partially implemented, unimplemented, unverified or blocked. The rule for each state is in `AGENTS.md`.
- Runtime dependencies are `numpy`, `scipy` and `pyyaml`. `pytest` and `ruff` are in the `dev` extra. `matplotlib` is in the `figures` extra because no module imports it yet. PyBullet and the oracle stay optional.
- `scripts/check.py` compiles the sources, runs `ruff` when it is present, runs the tests and parses every example scenario. `.github/workflows/ci.yml` runs the same script on Ubuntu and Windows with Python 3.11. The workflow has not run on GitHub, because the repository has no remote.
- `.gitattributes` fixes line endings on every platform. The license is MIT. The robot description keeps its own BSD-3-Clause license.
- The older `WorkcellFit Project Plan.md` was folded into this document and removed. Git history keeps it.

### 16.15 Process constraints and welding

Implemented December 2026.

- **Small interface, no plugin framework.** `workcellfit/processes/base.py`
defines a `ProcessConstraint` with `name`, `failure_reason`, `desired_axes`,
`candidate_axes`, `check`, `summary`, `describe` and `conventions`. The shared
engine still owns FK/IK, joint limits, path continuity, collision, base
placement and robustness. The process module only supplies acceptable tool
axes and checks actual tool axes against the workpiece. `pathik.py`,
`placement/feasibility.py` and `validation.py` talk to a callback and frame
list, not to welding code.
- **Only welding is implemented.** `workcellfit/processes/welding.py` provides
configurable work-angle and travel-angle limits, a desired torch orientation
and symmetric angular tolerances. Scenario key `process.type` must be
`welding`; another value is a clear scenario error.
- **Frame conventions, part frame:**
  - `T` is the unit seam tangent in waypoint order (the travel direction).
  - `N` is the outward surface normal supplied by `process.surface_normal`.
    It is normalised and projected perpendicular to `T`.
  - `L = N x T`, so `(T, L, N)` is right-handed.
  - The tool frame is the TCP after `tcp_offset`. Local `+Z` points from the
    torch body toward the workpiece. The torch is rotationally symmetric
    about `+Z`; spin about `+Z` is still sampled.
  - The reference at zero angles is `-N`, straight into the workpiece.
  - Work angle is the signed angle from `-N` toward `+L` in the plane
    perpendicular to `T`.
  - Travel angle is the signed angle from `-N` toward `+T` in the plane
    perpendicular to `L`.
  - The axis for angles `a` and `b` is proportional to
    `-N + tan(a) L + tan(b) T`; both angles must stay inside (-90, 90) degrees.
  - Reversing the waypoint order reverses `T` and `L`, so the same signed
    work and travel angles mirror the tool about `N`.
- **Scenario settings.** A `process:` block needs `type: welding` and
`surface_normal` (one vector or one per waypoint). Give either:
  - `work_angle_deg` and `travel_angle_deg` as the nominal desired angles, or
  - `seam.torch_axis` as the explicit desired torch axis (one vector or one
    per waypoint).

  In both cases `work_angle_tolerance_deg`, `travel_angle_tolerance_deg` and
  optional `angle_step_deg` configure the symmetric windows. Omitting a
  tolerance means zero tolerance; omitting `angle_step_deg` samples the
  nominal angle and both tolerance bounds. Supplying both nominal angles and
  `seam.torch_axis` is an error, not a silent override.
- **Where it is evaluated.** Candidate tool axes are generated for every
waypoint, so the grid, path solver, dense validation and robustness trials
all use the process limits. After IK, the actual TCP `+Z` axis from forward
kinematics is checked at every waypoint. A failure uses reason `orientation`;
robustness maps it to category `orientation_failure`, and the shared outcome
label set gains `orientation_failure`. The examples are
`scenarios/welding_seam.yaml` (2 of 3 feasible) and
`scenarios/welding_orientation_failure.yaml` (1 of 2 feasible).
- **Limits.** Angular tolerances are sampled on a finite grid, never a
continuous guarantee. Numerical slack of 0.0001 degree absorbs IK rotation
residual on a tolerance boundary without changing any practical limit. Only
orientation is gated: stand-off distance, torch geometry, heat input, weld
quality and industrial welding standards are not validated. The examples use
synthetic geometry and one robot. Do not describe a pass as industrial
welding validation.
- **Future processes.** The same interface can support other manufacturing
processes without changing FK/IK, joint limits, path continuity, collision,
placement or robustness:
  - **Painting:** add a painting constraint with a stand-off distance from
    `positions` and the tool tip, and a spray-axis orientation tolerance. The
    existing seam normal can define the surface to spray; the position check
    becomes a first-class requirement instead of being ignored.
  - **Drilling:** add a drilling constraint that aligns the tool axis with a
    hole axis (workpiece normal) within an angular tolerance and checks the
    approach direction so the tool enters from free space.
  - **Cutting:** add a cutting constraint with tool orientation limits and a
    stand-off interval from the cut surface. It can reuse the same normal and
    tangent frame and sampled candidate axes.

  Each future process needs one class implementing the interface and one
  scenario parser branch for its `process.type`; the robotics engine stays
  unchanged. Do not add those processes until they can be tested and
documented with the same honesty about sampling and validation.

### 16.16 v1 browser application (product-completion phase)

- **Decision.** The browser layer is no longer a frozen typed-form viewer.
  The owner asked for WorkcellFit v1: scenario selection, full engine
  integration, robustness, results presentation, deployment support and a
  professional industrial interface, while preserving the existing colour
  identity and plain HTML/CSS/JS stack. This section records that decision
  and replaces the "web layer stays thin, do not redesign" rule in AGENTS.md
  for the v1 application.
- **Architecture.** The Python engine stays the single source of truth. The
  browser only sends a scenario id and validated overrides (base pose, trial
  count, seed, placements, dense factor). `web/scenarios.py` exposes an
  allowlist of bundled YAML scenario ids and parsed configuration derived
  through `scenario.py`; no server path, upload or custom YAML is accepted.
  `web/service.py` calls the same functions as the CLI (`evaluate_path`,
  `evaluate_placement`, `search_placements`/`iter_placements`,
  `run_robustness_comparison`, `run_dense_validation`) with the same seeds
  and settings, and reuses `export.py` documents for robustness, dense,
  process and collision configuration. `web/server.py` serves the static
  files, the JSON API, health check, request-size limit, security headers and
  a concurrency cap. The frontend does no FK, IK, collision or welding maths;
  it displays results and maps engine-provided geometry into the plan view.
- **Endpoints.** `GET /api/health`, `GET /api/scenarios`,
  `GET /api/scenarios/<id>`, `POST /api/evaluate`, `POST /api/grid`
  (NDJSON stream), `POST /api/robustness`, `POST /api/validation`; the old
  typed `/api/evaluate` and `/api/search` payloads remain for compatibility.
- **Limits and honesty.** Approved bundled scenarios only. Candidate cap 400,
  body cap 32 KiB, default trials cap 100, robustness placements cap 5, dense
  placements cap 3, heavy jobs cap 2 (all overridable by environment
  variables for hosting). A request over a limit is rejected; trial counts
  are never silently reduced. Capability flags are reported as passed,
  failed, not checked, not applicable or not evaluated; skipped checks are
  never shown as passed. The page shows elapsed time and real finished/total
  counts only, never estimated completion percentages for robustness.
- **Deployment.** `render.yaml` (Render blueprint), `Dockerfile` and
  `DEPLOYMENT.md` prepare hosting with `PORT` support, `/api/health`, curated
  demo scenarios and lower limits. No public deployment was completed in
  this phase; the README must not claim a live URL until one exists.

### 16.17 Independent FK, Jacobian and IK validation

Implemented December 2026.

- `workcellfit/kinematics/crosscheck.py` is validation code only; no engine
  module imports it and the optional robotics library is imported only inside
  functions. `scripts/kinematics_validation.py` writes the reproducible JSON
  report, and `tests/test_kinematics_oracle.py` skips when the oracle is
  absent. `tests/test_kinematics_validation.py` runs without the oracle.
- Reference: `roboticstoolbox-python` 1.5.0 (spatialmath 1.1.19, xacrodoc
  2.0.2) in a separate Python 3.13 environment. The pinned UR10e xacro is
  expanded by xacrodoc, mesh/visual/inertial elements are stripped, and
  Robotics Toolbox loads the chain with its own parser and FK. Joint limits
  agree exactly with WorkcellFit.
- FK: 746 valid configurations, seed 20261218, including home, reference,
  random, near-limit, joint-combination, TCP-frame and base-frame cases. Max
  position error 5.579e-16 m, max orientation error 3.721e-16 rad. Acceptance
  limits are 1e-9 m and 1e-9 rad, far above float64 round-off and far below
  physical robot accuracy.
- Jacobian: 58 configurations compared with central finite differences of the
  reference FK at step 1e-6 rad. Max linear error 3.281e-10, max angular
  error 2.039e-10. A step study from 1e-5 to 1e-8 rad shows the expected
  truncation/round-off trade-off. TCP and base-frame conventions match.
- IK: 86 reachable targets generated by reference FK plus 3 targets outside
  the proven triangle-inequality reach bound (1.6272927823831849 m). At
  default settings, 83/86 reachable targets succeed (96.5%), 0 joint-limit
  violations, and every success is confirmed by the reference FK. The 3
  failures are near-singular failed searches; 2 succeed with 20 restarts and
  all 3 succeed from the generating configuration. Unreachable targets are
  labelled proven unreachable by the bound; failed attempts alone are never
  called proof.
- No genuine implementation bug was found; no engine code was changed and no
  tolerance was loosened. Scope limits: UR10e only, finite samples, numeric IK
  and no analytic branch completeness, path-continuous IK not in the oracle
  comparison. Full report and beginner notes: `docs/FK_IK_VALIDATION.md`.

### 16.18 Custom workcell editor

Implemented December 2026 on `feature/custom-workcell`.

- **Layer, not a new engine.** `workcell.py` normalizes an engineering JSON
  description (robot search, box workpiece, box fixtures, seam on a workpiece
  face, collision and evaluation options), compiles it into the existing
  scenario document and passes that document through `scenario.parse_scenario`.
  The engine modules do not import `workcell.py`; all checks reuse the same
  path, welding, collision, robustness and dense code.
- **Frames.** World frame: metres, +Z up; editor fields use millimetres. Robot
  base candidates are x, y, z and yaw with base +Z vertical. Workpiece frame:
  origin at the box centre, +X length, +Y width, +Z height, pose stored as
  `part.pose`. Seam points are `(u, v)` millimetres on one named face; the face
  normal is the surface normal and waypoint order is travel. Faces map top and
  bottom to local X/Y, left and right to local Y/Z, front and back to local
  X/Z. Work and travel angles compile to the existing `process` welding block;
  with orientation off, tool +Z is the inward face normal.
- **Mounting limits.** Floor mounting supports a base search region with
  z zero or positive. Fixed `custom_pose` compiles one upright base pose.
  `wall` is accepted by normalization but rejected by the compiler with an
  explicit message because the base grid stores only x, y, z and yaw, so a
  tilted base +Z axis cannot be represented or validated.
- **Fixtures and collision.** Boxes in the world frame. Participating objects
  compile to `collision.fixtures`; the workpiece becomes fixture name
  `workpiece` when enabled. Non-participating objects stay preview-only.
  Each participating object can allow torch-side contact (ignore `wrist_3`).
- **Preview.** `preview_geometry` computes world outlines, seam points, normal,
  torch axis, workpiece frame axes, unique candidate XY and grid values. The
  page draws plan (XY) and elevation (XZ) views from those values and shifts
  an object on drag before sending the edited numbers to the server. No
  kinematics or transforms are re-implemented in JavaScript.
- **Export and reload.** Export is canonical existing-schema scenario YAML
  plus a `# workcellfit-workcell-v1: <base64 JSON>` comment. It runs in the
  CLI. Reload uses `yaml.safe_load` only, requires the YAML to parse as a
  scenario, decodes the metadata, compiles it and requires the compiled
  document to match the YAML values; paths are never read from the request.
- **Premade copy.** `workcell_from_scenario` keeps world seam points, torch
  axes, base grid, collision fixtures and enabled options, wraps the seam in
  a new workpiece box and keeps the premade behaviour (part not in collision).
- **API and UI limits.** `POST /api/workcells/compile`, `POST
  /api/workcells/validate`, `GET /api/scenarios/<id>/workcell`; existing
  evaluation endpoints accept `{"workcell": spec}`. Limits: UR10e only, max 8
  fixtures, 200 waypoints, 5000 grid candidates (server candidate cap still
  applies to checks), saved workcells in browser `localStorage`, import body
  capped at 32 KiB. No CAD import, seam extraction, robot program, real-time
  control or physics simulation. Tests: `tests/test_workcell.py`.

