# WorkcellFit: Robot Reachability and Base-Placement Tool for Welding Cells

*Project plan and technical design. Prepared December 2026.*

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

| Module | Responsibility |
| --- | --- |
| `robots` | Load URDFs and datasheet metadata; expose kinematic chain, joint limits, link geometry, TCP |
| `kinematics` | Forward kinematics, Jacobian, analytic IK where available, numerical IK fallback, manipulability |
| `reachability` | Voxelized capability map per robot; forward and inverse queries; cached to disk |
| `tasks` | Seam representation, tolerance cones, free-spin sampling |
| `pathik` | Path-continuous IK (layered graph and dynamic programming) |
| `collision` | Wrapper over PyBullet or python-fcl; robot-versus-environment and self-collision checks |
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

- **Core:** Python, NumPy, SciPy; a robotics library for kinematics (for example Robotics Toolbox for Python, ikpy, or your own implementation validated against one); PyBullet or python-fcl for collision; pymoo or `cma` for optimization.
- **Data:** YAML scenarios, JSON/CSV results, NumPy or Parquet caches. No database needed.
- **Viewer:** Plotly or three.js reading the exported results; FastAPI only if you want a live link to the engine.
- **Quality:** pytest, type hints, continuous integration on GitHub.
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
- torch axis within a cone defined by work-angle and travel-angle tolerances,
- spin about the torch axis free (sampled, for example every 10 to 15 degrees).

This is what makes the problem richer than point reachability and is the technical heart of the project.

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

Use an existing library rather than writing one. Start with robot links as capsules and fixtures as boxes; move to meshes with convex decomposition once the pipeline works. Check robot-versus-environment, tool-versus-part (allowing intended contact at the seam), and self-collision. Report minimum clearance, not just a boolean.

### 6.6 Optimization

- **Baseline:** exhaustive grid with the reachability pre-filter.
- **Comparison:** CMA-ES or particle-swarm search on the continuous base pose, with infeasibility handled by penalty or constraint.
- **Multi-objective:** NSGA-II over robustness, footprint or distance-from-part, and minimum manipulability. Present the Pareto set, not a single score.
- **Research question for the report:** how much does the optimizer improve on the grid, and at what cost in evaluations?

### 6.6.1 Scoring metrics

| Metric | Meaning |
| --- | --- |
| Reach margin | Smallest fraction of maximum reach used along the seam |
| Min manipulability | Lowest Yoshikawa value along the chosen path |
| Joint-limit margin | Smallest normalized distance to any joint limit |
| Collision clearance | Smallest distance between robot or tool and obstacles |
| Robustness | Fraction of perturbed samples that remain feasible |
| Tolerated error | Largest base offset that keeps feasibility above a threshold |
| Footprint proxy | Base distance from the part or cell reference |

### 6.7 Robustness analysis

Real bases are not installed exactly and parts are not positioned exactly. For each shortlisted placement:

1. Sample perturbations of base pose and part pose from the uncertainty model.
2. Re-run the feasibility check (use the cached map and a reduced seam sampling for speed).
3. Report the feasibility fraction and a tolerated-error radius.

This turns binary reachable-or-not into a margin-aware recommendation, which is closer to how engineers actually reason.

### 6.8 Explanations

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

Suggested resources: Peter Corke's *Robotics, Vision and Control* and the Robotics Toolbox documentation; Lynch and Park's *Modern Robotics* (and its free lectures); the Reuleaux and RM4D papers for reachability; the pymoo documentation for multi-objective optimization.

## 8. Data Sources

- **Kinematics and meshes:** ROS-Industrial support packages (Universal Robots, KUKA, Fanuc, ABB, Motoman). Check licenses for meshes.
- **Specifications:** manufacturer datasheets for payload, reach, repeatability, axis ranges, and working-envelope diagrams.
- **Reach ground truth:** the published working-range drawings in datasheets.
- **Scenarios:** parameterized and generated by you, and described as synthetic. Do not present them as real factory data.
- **Prices (only if you add cost later):** treat as assumptions with ranges and label the source of each figure.

## 9. Validation Plan

Validation is what separates this from a toy. Plan it as a first-class deliverable.

1. **Kinematic correctness:** IK round-trip tests; FK against a reference library; unit tests for transforms.
2. **Datasheet check:** computed envelope against the manufacturer reach diagram; target agreement within a few percent of stated reach.
3. **Cross-tool agreement:** run identical scenes in RoboDK (via its API) or MoveIt and compare per-pose reachability and per-seam feasibility. Check licensing and trial terms before relying on RoboDK or any commercial tool.
4. **Literature reproduction:** reproduce a reachability-map result from Reuleaux or a base-placement paper on a comparable robot.
5. **Self-consistency:** any placement reported as feasible must pass a dense independent check, and perturbations within the claimed tolerated error must remain feasible.
6. **Benchmark suite (10 to 20 scenarios):** flat plate with a straight seam, L-shaped seam, circular seam, box edges, tube-to-plate, each with and without obstacles, run on at least two robots.
7. **Expert review:** a short case study reviewed by a robotics professor or an automation engineer.

Report agreement as numbers (for example percent of candidate poses where the tools agree) and discuss every disagreement honestly.

## 10. The Viewer (the 20%)

Keep it small and useful for demos and debugging:

- Robot, part, seam, and fixtures in 3D.
- A heatmap of base positions colored by score.
- Click or slider to choose a base pose and animate the robot along the seam; points that fail are highlighted with the reason.
- A table of the Pareto set.

Implement it as a static page that loads exported JSON, so it needs no backend. Add a FastAPI wrapper only if time remains.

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
