# AGENTS.md

Guide for a new contributor or an AI coding session. Read this file first,
then `STATUS.md` for the feature states and `PROJECT.md` for the design and
the locked decisions.

## What this project is

WorkcellFit is a Python screening tool for robot base placement in welding
cells. For one fixed robot, it searches base poses and checks whether a whole
seam is reachable in one continuous motion. It reports the quality of each
placement and how the placement survives base and part position error.

It is not a simulator, a safety tool or a production planner. Collision
screening exists, but it uses conservative convex hulls and simplified box
fixtures. State this limit in code, output and documentation.

**Effort split:** about 80% engine and validation, about 20% visualization.
The v1 browser application (scenario selector, full checks, robustness, dense
validation, plan view) is the supported interface after the decision in
`PROJECT.md` section 16.16. The browser only sends settings and shows results;
it must not contain robotics calculations.

## Commands

Use the virtual environment in the repository root.

```bash
# Windows (Git Bash)
./.venv/Scripts/python -m pytest
./.venv/Scripts/python -m workcellfit scenarios/path_seam.yaml --out results
./.venv/Scripts/python scripts/check.py

# macOS or Linux
python -m pytest
python -m workcellfit scenarios/path_seam.yaml --out results
python scripts/check.py
```

`scripts/check.py` compiles the sources, runs `ruff` when it is installed,
runs the tests and parses every scenario. Use it before a commit. Add
`--robot-dir` to the CLI to point at a different robot description.

The viewer is `python -m workcellfit.web`. The v1 page loads approved bundled
scenarios through `web/scenarios.py`, calls the engine through `web/service.py`
and shows the grid and the outcome labels from `placement/outcome.py`. The
custom workcell tab sends its form to `workcell.py`, which compiles it into the
same scenario schema before the engine runs. Make further design changes
through a new decision in `PROJECT.md` section 16.

## Repository map

```
workcellfit/
  transform.py        SE(3) helpers: rotations, transforms, inverse, rotation vector
  robots/             joint model, URDF parser, XACRO expander, robot catalog
  kinematics/         forward kinematics, geometric Jacobian, DLS inverse
                      kinematics, manipulability; crosscheck.py is validation-only
                      and is never imported by engine modules
  tasks/              seam representation, candidate frames and free-spin sampling
  processes/          small process interface and welding work/travel-angle constraints
  placement/          per-waypoint feasibility, joint margin, base grid search
  collision/          convex hulls, GJK, box obstacles, sampled path checks
  pathik.py           path-continuous IK: layered graph and dynamic programming
  validation.py       dense re-check of a placement, tool-deviation report
  robustness.py       Monte Carlo pose perturbation, optional collision, Wilson interval
  scenario.py         YAML scenario parsing and validation
  workcell.py         custom workcell validation, compiler, YAML export/reload, premade copy
  cli.py              command line and summary output
  export.py           JSON and CSV result documents
  web/                local viewer: live base grid, per-cell details, custom workcell editor
data/robots/          pinned UR10e description; provenance in SOURCES.md
scenarios/            reproducible example scenarios
scripts/              measurement and check scripts
tests/                pytest suite, synthetic arms plus the UR10e
BENCHMARKS.md         measured runs, settings, runtimes and manual browser rows
docs/                 validation reports (FK_IK_VALIDATION.md, COLLISION_VALIDATION.md) and screenshots
                      (v1/ and custom-workcell/)
```

## Data flow

1. `scenario.py` reads one YAML file into a `Scenario`.
2. `robots.catalog.load_robot` expands the XACRO and parses the URDF into a
   `RobotModel`.
3. `placement.grid` generates base poses. Each pose is checked either per
   waypoint (`placement.feasibility`) or as a continuous path (`pathik`).
   When a `process` block is present, `tasks.seam` asks the process constraint
   for acceptable tool axes and validates actual TCP orientations at every
   waypoint. The core engine does not import welding code.
4. Optional stages: `robustness` perturbs the poses and re-runs the path
   check, with optional collision; `validation` densifies the seam (keeping the
   process constraint) and re-runs the path check.
5. `cli.py` prints the summary and `export.py` writes JSON and CSV.
6. For a custom workcell, `workcell.py` validates the engineering description
   and builds the scenario document that step 1 parses. The compiled scenario
   then follows the same engine path as a premade scenario.

The base pose search is exhaustive on a grid. There is no optimizer and no
reachability map yet.

## Technical scope

Present and tested:

- SE(3) transforms, forward kinematics, geometric Jacobian, Yoshikawa
  manipulability.
- Numerical inverse kinematics (damped least squares with restarts). Own
  code, built on NumPy and SciPy.
- UR10e kinematic chain from the pinned ROS-Industrial description.
- Per-waypoint feasibility with a joint-limit margin.
- Path-continuous IK with a joint-jump limit.
- Collision screening with convex hulls and box obstacles.
- Sampled path collision between waypoints, with a configurable joint step
  and adaptive refinement near low clearance.
- Sampled dense continuity check and tool deviation from the chord.
- Preliminary robustness with a 95% Wilson interval, failure categories and
  optional sampled collision per trial. Collision is still sampled, not
  continuous.
- Welding process constraints: configurable work-angle and travel-angle
  limits, desired torch axis, angular tolerances and `orientation` failures.
  The conventions are in `processes/welding.py` and `PROJECT.md` 16.15.
- YAML scenarios, JSON and CSV export, CLI.

Not present:

- Collision results are sampled, not continuous. Convex hulls and box
  fixtures are simplified; the method is not industrially validated.
- Welding orientation limits are sampled on a finite angular grid, not
  continuous. Only tool orientation is gated; stand-off and weld quality are
  not checked. WorkcellFit has no industrial welding validation.
- Painting, drilling and cutting constraints are not implemented; only the
  `processes/base.py` interface is ready for them.
- Reachability map, optimizer, second robot, failure explanations,
  benchmark suite, cycle time.

Do not describe a sampled result as a proof. Do not describe a placement as
collision-free.

## Coding conventions

- Python 3.11, standard library plus the approved dependencies. No new
  package without asking first.
- Type hints on public functions. `from __future__ import annotations`.
- Dataclasses for settings and results. Frozen where the value must not
  change.
- Units in names and docstrings: metres, degrees in scenario files, radians
  in the engine.
- Module docstrings explain what the module does and what it does not prove.
  Keep that honesty when you edit.
- Unknown scenario keys are an error. Keep it that way.
- Errors for bad input are `ValueError` or `ScenarioError`, not asserts.
- Do not rewrite a working module for style alone.

## Testing requirements

- Every new behaviour needs a test in `tests/`. A bug fix needs a test that
  fails before the fix.
- Prefer synthetic arms from `tests/conftest.py` for unit tests; they have
  closed-form answers. Use the UR10e for integration tests.
- Tests must be deterministic. Pass an explicit seed to any random stream.
  Never depend on wall-clock time or runtime values.
- Tests must not use the network and must not write outside `tmp_path`.
- Keep the suite fast. A full run takes between one and two minutes on the
  development machine.
- Example scenarios in `scenarios/` must stay valid; `tests/test_examples.py`
  parses them and runs one end to end.

## Feature states

Use exactly these words:

- **implemented**: the code exists, a test covers it, and an example or the
  CLI can show it.
- **partially implemented**: a real but limited part exists; say what the
  limit is.
- **unimplemented**: no code.
- **unverified**: code exists but no test or measurement confirms it.
- **blocked**: cannot proceed for an external reason; name the reason.

`STATUS.md` is the only detailed table. Change it in the same commit as the
feature.

## Known limitations

- Collision is screened with conservative convex hulls; a feasible path can still pass through a fixture that the hulls miss.
- Path collision samples use a configurable step (default 0.10 rad). Adaptive
  refinement can reach 0.01 rad near obstacles, but a thin obstacle can still
  sit between two samples. `max_samples` can make the step coarser than the
  wanted resolution on a long move.
- The free spin of the torch and the process angular tolerance are sampled on
  finite grids. A missing path is "no path at this sampling resolution".
- A process orientation failure means no process-valid tool frame was found
  within the sampled grid and IK restarts. It is not a proof that no physical
  orientation exists.
- IK is numerical. A failure means no solution was found.
- The dense check and the robustness test are sampled, not proofs.
- The robustness threshold is an acceptance rule, not a guarantee. The
  interval is approximate because the trials share one random stream.
- Collision-enabled robustness adds sampled collision checks per trial. A
  pass means no collision was found at the stated samples, not that the path
  is collision-free. Collision checks use the base pose to place the robot in
  the world frame; fixtures are still simplified boxes.
- The collision distance is checked against analytic formulas and cross-checked
  against Python-FCL. That validates the arithmetic, not the convex hull, the
  URDF or the kinematics. Python-FCL is a validation-only extra; engine modules
  must not import it.
- FK, the geometric Jacobian and IK are cross-checked against
  Robotics Toolbox for Python 1.5.0 on the UR10e only. The comparison is a
  finite sample, the IK solver is numerical (3 of 86 reachable targets failed
  near singularities at default restarts), and unreachability is proven only
  outside the triangle-inequality reach bound. Path-continuous IK is not part
  of that comparison. See `docs/FK_IK_VALIDATION.md`.
- Only the UR10e is supported. The URDF is community data, cross-checked
  against the datasheet.
- The web page state after a failed request is not covered by an automated
  browser test. Grid colours, cell selection, metric overlay and the scenario
  checks were verified manually in the v1 browser run; see `STATUS.md`.

## Dependencies

- Runtime: `numpy`, `scipy`, `pyyaml`.
- Dev extra: `pytest`, `ruff`.
- Optional extras: `figures` (`matplotlib`, not imported yet), `collision`
  (`pybullet`), `oracle` (`roboticstoolbox-python`, used only by
  `scripts/kinematics_validation.py`, `kinematics/crosscheck.py` and the
  skipped-by-default oracle tests), `validation` (`python-fcl`, used only by
  `scripts/collision_validation.py` and the skipped-by-default cross-check
  test).
- Nothing else is added without asking first. A test-only oracle is allowed
  only as an extra and must never be imported by engine modules.

## Git workflow

- One concern per commit. Use the imperative mood, as in the history:
  "Add ...", "Fix ...", "Document ...".
- Commit the code, its tests, the status row and the docs together.
- Do not rewrite history, force-push or amend a pushed commit.
- Do not commit generated results. `results/` and caches are ignored.
- Run `python scripts/check.py` before a commit. State in the commit message
  what was checked.
- Do not push or publish without the user's approval.
