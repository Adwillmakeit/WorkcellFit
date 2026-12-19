"""Scenario-driven browser API backed by the existing Python engine.

Every number the page shows is computed here by the same engine calls the
command line uses: scanario YAML parsing, path-continuous IK or per-waypoint
feasibility, welding process constraints, sampled collision, robustness and
dense validation. The frontend only sends the scenario id and a few validated
options; it never re-implements kinematics, collision or welding maths.

Limits are enforced before work starts. A request that asks for more than the
server allows is rejected with a clear message; requested trial counts are
never silently reduced.
"""

from __future__ import annotations

import dataclasses
import math
import os
import threading
import time
from contextlib import contextmanager
from functools import lru_cache
from pathlib import Path

import numpy as np

from workcellfit.cli import _path_check_settings
from workcellfit.collision import CollisionChecker, Obstacle, load_collision_model, make_box
from workcellfit.collision.geometry import transform_vertices
from workcellfit.export import (
    collision_document,
    dense_document,
    process_document,
    robustness_document,
)
from workcellfit.pathik import evaluate_path
from workcellfit.placement import (
    evaluate_placement,
    max_reach,
    placement_status,
    search_placements,
)
from workcellfit.robots.catalog import load_robot
from workcellfit.robustness import PlacementComparison, run_robustness_comparison
from workcellfit.scenario import Scenario
from workcellfit.transform import transform
from workcellfit.validation import run_dense_validation
from workcellfit.web.scenarios import (
    ScenarioNotFound,
    approved_ids,
    load_approved,
    project_root,
    scenario_detail,
    scenario_detail_for,
    scenario_summary,
)
from workcellfit.workcell import (
    compile_workcell,
    export_yaml,
    parse_exported_yaml,
    preview_geometry,
    workcell_from_scenario,
)

MAX_BODY_BYTES = 32 * 1024
DEFAULT_MAX_TRIALS = 100
DEFAULT_MAX_ROBUSTNESS_PLACEMENTS = 5
DEFAULT_MAX_DENSE_PLACEMENTS = 3
DEFAULT_MAX_CANDIDATES = 400


class BusyError(RuntimeError):
    """All heavy work slots are in use; try again shortly."""


class LimitError(ValueError):
    """The request exceeds a documented server limit."""


def _env_int(name: str, default: int, low: int, high: int) -> int:
    raw = os.environ.get(name)
    if raw is None or raw.strip() == "":
        return default
    try:
        value = int(raw)
    except ValueError:
        return default
    return max(low, min(high, value))


def limits() -> dict:
    """Current request limits, read from the environment."""
    return {
        "max_body_bytes": MAX_BODY_BYTES,
        "max_candidates": _env_int(
            "WORKCELLFIT_MAX_CANDIDATES", DEFAULT_MAX_CANDIDATES, 1, 1000
        ),
        "max_trials": _env_int(
            "WORKCELLFIT_MAX_TRIALS", DEFAULT_MAX_TRIALS, 1, 10000
        ),
        "max_robustness_placements": _env_int(
            "WORKCELLFIT_MAX_ROBUSTNESS_PLACEMENTS",
            DEFAULT_MAX_ROBUSTNESS_PLACEMENTS,
            1,
            20,
        ),
        "max_dense_placements": _env_int(
            "WORKCELLFIT_MAX_DENSE_PLACEMENTS",
            DEFAULT_MAX_DENSE_PLACEMENTS,
            1,
            10,
        ),
        "max_concurrent_jobs": _env_int("WORKCELLFIT_MAX_CONCURRENT_JOBS", 2, 1, 8),
        "demo_mode": os.environ.get("WORKCELLFIT_DEMO", "").strip() in ("1", "true", "yes"),
    }


_job_lock = threading.Lock()
_job_slots: dict[int, threading.BoundedSemaphore] = {}


def _job_semaphore() -> threading.BoundedSemaphore:
    size = limits()["max_concurrent_jobs"]
    with _job_lock:
        semaphore = _job_slots.get(size)
        if semaphore is None:
            semaphore = threading.BoundedSemaphore(size)
            _job_slots[size] = semaphore
        return semaphore


def job_semaphore() -> threading.BoundedSemaphore:
    """The process-wide semaphore that bounds heavy checks."""
    return _job_semaphore()


@contextmanager
def job_slot():
    """Hold one heavy-work slot, or fail fast instead of queueing forever."""
    semaphore = _job_semaphore()
    if not semaphore.acquire(blocking=False):
        raise BusyError(
            "the server is busy with other checks; wait for them to finish and try again"
        )
    try:
        yield
    finally:
        semaphore.release()


def _model(scenario: Scenario):
    return load_robot(scenario.robot, project_root() / "data" / "robots" / scenario.robot)


@lru_cache(maxsize=4)
def _collision_robot(robot: str, root: str):
    model = load_robot(robot, Path(root) / "data" / "robots" / robot)
    return load_collision_model(model, Path(root) / "data" / "robots" / robot)


def _collision_checker(scenario: Scenario) -> CollisionChecker | None:
    if scenario.collision is None:
        return None
    model = _model(scenario)
    robot = _collision_robot(scenario.robot, str(project_root()))
    obstacles = []
    for fixture in scenario.collision.fixtures:
        box = make_box(fixture.size_m)
        vertices = transform_vertices(box.vertices, transform(fixture.xyz, fixture.rpy_deg))
        ignore = (
            frozenset({"wrist_3_link"}) if fixture.allow_tool_contact else frozenset()
        )
        obstacles.append(Obstacle(name=fixture.name, vertices=vertices, ignore_links=ignore))
    return CollisionChecker(
        model=model,
        robot=robot,
        obstacles=tuple(obstacles),
        self_collision=scenario.collision.self_collision,
    )


def _evaluate_path_pose(scenario: Scenario, base_pose, rng, checker, settings):
    model = _model(scenario)
    return evaluate_path(
        model,
        scenario.seam,
        base_pose,
        part_pose=scenario.part_pose,
        criteria=scenario.criteria,
        tcp_offset=scenario.tcp_offset,
        restarts=scenario.restarts,
        rng=rng,
        max_joint_jump=np.radians(scenario.path.max_joint_jump_deg),
        seeds_per_layer=scenario.path.seeds_per_layer,
        collision_checker=checker,
        collision_settings=settings,
    )


def _grid_results(scenario: Scenario, checker, settings) -> list:
    """Run the scenario grid exactly as the CLI does, in grid order."""
    model = _model(scenario)
    if scenario.path is None:
        return search_placements(
            model,
            scenario.seam,
            scenario.grid,
            part_pose=scenario.part_pose,
            criteria=scenario.criteria,
            tcp_offset=scenario.tcp_offset,
            restarts=scenario.restarts,
            seed=scenario.seed,
            collision_checker=checker,
            collision_settings=settings,
        )
    rng = np.random.default_rng(scenario.seed)
    return [
        _evaluate_path_pose(scenario, base_pose, rng, checker, settings)
        for base_pose in scenario.grid.poses()
    ]


def _evaluate_one(scenario, base_pose, rng, checker, settings):
    if scenario.path is None:
        return evaluate_placement(
            _model(scenario),
            scenario.seam,
            base_pose,
            part_pose=scenario.part_pose,
            criteria=scenario.criteria,
            tcp_offset=scenario.tcp_offset,
            restarts=scenario.restarts,
            rng=rng,
            collision_checker=checker,
            collision_settings=settings,
        )
    return _evaluate_path_pose(scenario, base_pose, rng, checker, settings)


def _evaluate_pose(scenario: Scenario, base_pose: np.ndarray):
    """Evaluate one base pose, matching the CLI grid result when it is on the grid."""
    checker = _collision_checker(scenario)
    settings = _path_check_settings(scenario)
    poses = list(scenario.grid.poses())
    match = next(
        (index for index, pose in enumerate(poses) if np.allclose(pose, base_pose, atol=1e-9)),
        None,
    )
    rng = np.random.default_rng(scenario.seed)
    if match is None:
        return _evaluate_one(scenario, base_pose, rng, checker, settings)
    # Use the same random stream as the grid, so the single check agrees with
    # the grid row for this base pose.
    result = None
    for pose in poses[: match + 1]:
        result = _evaluate_one(scenario, pose, rng, checker, settings)
    return result


def _pose_json(base_pose) -> dict:
    matrix = np.asarray(base_pose, dtype=float)
    return {
        "x_mm": round(float(matrix[0, 3]) * 1000.0, 2),
        "y_mm": round(float(matrix[1, 3]) * 1000.0, 2),
        "z_mm": round(float(matrix[2, 3]) * 1000.0, 2),
        "yaw_deg": round(math.degrees(math.atan2(matrix[1, 0], matrix[0, 0])), 2),
    }


def _checks(result, scenario: Scenario, feasible: bool) -> dict:
    """Per-check status for one placement, derived from engine output only."""
    failures = tuple(getattr(result, "failures", ()) or ())
    reasons = {item.reason for item in failures}
    collisions = tuple(getattr(result, "collisions", ()) or ())
    collision_checked = bool(getattr(result, "collision_checked", False))

    def simple(failed_reason: str) -> str:
        if failed_reason in reasons:
            return "failed"
        return "passed"

    path_status = "not_checked"
    if scenario.path is not None:
        if "discontinuous" in reasons:
            path_status = "failed"
        elif feasible:
            path_status = "passed"

    process_status = "not_applicable"
    if scenario.process is not None:
        if "orientation" in reasons:
            process_status = "failed"
        elif feasible:
            process_status = "passed"
        else:
            process_status = "not_checked"

    collision_status = "not_checked"
    if collision_checked:
        if "collision" in reasons or collisions:
            collision_status = "failed"
        elif feasible:
            collision_status = "passed"
        else:
            collision_status = "not_checked"

    return {
        "kinematics": simple("unreachable"),
        "joint_limits": simple("joint_limit"),
        "path_continuity": path_status,
        "process_orientation": process_status,
        "collision": collision_status,
        "robustness": "not_evaluated",
    }


def _failure_detail(reason: str, scenario: Scenario) -> str:
    """Short explanation for a failure reason, using the scenario settings."""
    if reason == "orientation" and scenario.process is not None:
        return (
            "No reachable tool frame met the welding orientation limits at this "
            "waypoint. The solver tried the sampled tool axes inside the work "
            "and travel angle tolerances; see the process panel for values."
        )
    if reason == "collision":
        return "A collision was found at this waypoint or on the move before it."
    if reason == "discontinuous":
        return "Neighbouring waypoints have IK solutions, but no chain stays inside the joint-jump limit."
    if reason == "joint_limit":
        return "IK solved the pose, but a joint is outside the required limit margin."
    if reason == "unreachable":
        return "No IK solution was found inside the joint limits for any sampled tool frame."
    return "The engine reported a failure at this waypoint."


def placement_record(result, scenario: Scenario) -> dict:
    """JSON-safe record for one evaluated placement."""
    feasible = bool(result.feasible)
    record = {
        **_pose_json(result.base_pose),
        "feasible": feasible,
        "status": placement_status(result),
        "pass_rate": float(result.pass_rate),
        "required_pass_rate": float(getattr(result, "required_pass_rate", 1.0)),
        "reach_fraction": (
            None if result.reach_margin is None else float(result.reach_margin)
        ),
        "joint_margin": None if result.joint_margin is None else float(result.joint_margin),
        "min_manipulability": (
            None
            if result.min_manipulability is None
            else float(result.min_manipulability)
        ),
        "max_joint_step_deg": (
            None
            if getattr(result, "max_joint_step", None) is None
            else round(math.degrees(float(result.max_joint_step)), 4)
        ),
        "failures": [
            {
                "index": int(item.index),
                "reason": item.reason,
                "detail": _failure_detail(item.reason, scenario),
            }
            for item in result.failures
        ],
        "collisions": list(getattr(result, "collisions", ()) or ()),
        "collision_checked": bool(getattr(result, "collision_checked", False)),
        "collision_samples": int(getattr(result, "collision_samples", 0) or 0),
        "collision_refined_samples": int(
            getattr(result, "collision_refined_samples", 0) or 0
        ),
        "min_clearance_m": (
            None
            if getattr(result, "min_clearance", None) is None
            else float(result.min_clearance)
        ),
        "closest_pair": getattr(result, "closest_pair", None),
        "checks": _checks(result, scenario, feasible),
    }
    return record


def list_scenarios_payload() -> dict:
    items = [scenario_summary(scenario_id) for scenario_id in approved_ids()]
    return {"scenarios": items, "limits": limits()}


def scenario_payload(scenario_id: str) -> dict:
    try:
        return scenario_detail(scenario_id, limits())
    except ScenarioNotFound as exc:
        raise ValueError(str(exc)) from None


def _scenario_from_payload(payload: dict) -> tuple[Scenario, str]:
    """Resolve either an approved scenario id or a custom workcell object."""
    if "workcell" in payload:
        compiled = compile_workcell(payload["workcell"])
        scenario = compiled.scenario
        scenario_id = payload.get("scenario") or compiled.workcell["name"]
        if not isinstance(scenario_id, str) or not scenario_id:
            raise ValueError("scenario id must be a non-empty string")
    else:
        scenario_id = payload.get("scenario")
        if not isinstance(scenario_id, str) or not scenario_id:
            raise ValueError("scenario id is required")
        scenario, _path = load_approved(scenario_id)
    if scenario.grid.count > limits()["max_candidates"]:
        raise LimitError(
            f"scenario grid has {scenario.grid.count} candidates; this server allows "
            f"at most {limits()['max_candidates']}. Increase the step or narrow the bounds."
        )
    return scenario, scenario_id


def _workcell_bundle(compiled) -> dict:
    """Compiled custom workcell plus the same detail shape as a premade scenario."""
    server_limits = limits()
    workcell = compiled.workcell
    detail = scenario_detail_for(
        compiled.scenario,
        workcell["name"],
        file_name="custom-workcell.yaml",
        description=(
            "Custom workcell compiled through the normal scenario parser. "
            "World frame in metres; editor poses in millimetres."
        ),
        limits=server_limits,
    )
    detail["custom"] = True
    return {
        "workcell": workcell,
        "scenario": detail,
        "compiled": compiled.document,
        "yaml": export_yaml(workcell),
        "preview": preview_geometry(compiled),
        "limits": server_limits,
        "candidate_limit_exceeded": compiled.scenario.grid.count
        > server_limits["max_candidates"],
    }


def workcell_compile_payload(payload: dict) -> dict:
    """Validate, compile and preview a structured custom workcell."""
    if "workcell" not in payload:
        raise ValueError("workcell is required")
    compiled = compile_workcell(payload["workcell"])
    return _workcell_bundle(compiled)


def workcell_validate_payload(payload: dict) -> dict:
    """Safely reload a YAML export through safe_load, parse_scenario and metadata check."""
    if "yaml" not in payload:
        raise ValueError("yaml text is required")
    compiled = parse_exported_yaml(payload["yaml"])
    return _workcell_bundle(compiled)


def duplicate_scenario_payload(scenario_id: str) -> dict:
    """Make an editable custom workcell from a bundled premade scenario."""
    scenario, path = load_approved(scenario_id)
    copy_name = f"{scenario.name}_copy"
    if len(copy_name) > 64:
        copy_name = (scenario.name[:58] + "_copy")[:64]
    spec = workcell_from_scenario(scenario, name=copy_name)
    compiled = compile_workcell(spec)
    return {
        "source_scenario": scenario_id,
        "source_file": path.name,
        "workcell": compiled.workcell,
    }

def _base_pose(scenario: Scenario, base: dict) -> np.ndarray:
    if base is None:
        base = {}
    if not isinstance(base, dict):
        raise ValueError("base must be an object")
    xs = _axis(scenario.grid.x_m, scenario.grid.step_m)
    ys = _axis(scenario.grid.y_m, scenario.grid.step_m)
    zs = _axis(scenario.grid.z_m, scenario.grid.step_m)
    yaws = _axis(scenario.grid.yaw_deg, scenario.grid.step_yaw_deg)
    x_mm = _number(base.get("x_mm", xs[0]), "base.x_mm")
    y_mm = _number(base.get("y_mm", ys[0]), "base.y_mm")
    z_mm = _number(base.get("z_mm", zs[0]), "base.z_mm")
    yaw_deg = _number(base.get("yaw_deg", yaws[0]), "base.yaw_deg")
    return transform(
        (x_mm / 1000.0, y_mm / 1000.0, z_mm / 1000.0),
        (0.0, 0.0, math.radians(yaw_deg)),
    )


def _axis(bounds, step: float) -> list[float]:
    low, high = (float(value) for value in bounds)
    count = int(math.floor((high - low) / step + 1e-9)) + 1
    return [low + index * step for index in range(count)]


def _number(value, name: str) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{name} must be a finite number")
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"{name} must be a finite number") from None
    if not math.isfinite(number):
        raise ValueError(f"{name} must be a finite number")
    return number


def _integer(value, name: str) -> int:
    number = _number(value, name)
    if number != int(number):
        raise ValueError(f"{name} must be a whole number")
    return int(number)


def evaluate_scenario(payload: dict) -> dict:
    """Evaluate one base pose for a bundled or custom scenario with the full engine."""
    scenario, scenario_id = _scenario_from_payload(payload)
    base_pose = _base_pose(scenario, payload.get("base") or {})
    started = time.perf_counter()
    result = _evaluate_pose(scenario, base_pose)
    elapsed = time.perf_counter() - started
    record = placement_record(result, scenario)
    return {
        "scenario": scenario_id,
        "result": record,
        "elapsed_s": round(elapsed, 3),
        "path_enabled": scenario.path is not None,
        "collision_enabled": scenario.collision is not None,
        "process_enabled": scenario.process is not None,
        "collision_sampling": (
            None
            if scenario.collision is None
            else _path_check_settings(scenario).describe()
        ),
        "process": process_document(scenario),
        "collision": collision_document(scenario),
    }


@dataclasses.dataclass(frozen=True)
class ScenarioSearchPlan:
    scenario_id: str
    scenario: Scenario
    checker: object
    collision_settings: object


def grid_plan(payload: dict) -> ScenarioSearchPlan:
    scenario, scenario_id = _scenario_from_payload(payload)
    return ScenarioSearchPlan(
        scenario_id=scenario_id,
        scenario=scenario,
        checker=_collision_checker(scenario),
        collision_settings=_path_check_settings(scenario),
    )


def grid_events(plan: ScenarioSearchPlan):
    """Stream one ``start``, one event per grid candidate, then ``done``."""
    scenario = plan.scenario
    yield {
        "type": "start",
        "scenario": plan.scenario_id,
        "count": scenario.grid.count,
        "path_enabled": scenario.path is not None,
        "collision_enabled": scenario.collision is not None,
        "process_enabled": scenario.process is not None,
        "collision_sampling": (
            None
            if plan.collision_settings is None
            else plan.collision_settings.describe()
        ),
        "process_summary": (
            None if scenario.process is None else scenario.process.summary()
        ),
    }
    started = time.perf_counter()
    feasible = 0
    for done, result in enumerate(
        _grid_results(scenario, plan.checker, plan.collision_settings), 1
    ):
        candidate = placement_record(result, scenario)
        feasible += int(candidate["feasible"])
        yield {"type": "candidate", "done": done, "candidate": candidate}
    yield {
        "type": "done",
        "feasible": feasible,
        "count": scenario.grid.count,
        "runtime_s": round(time.perf_counter() - started, 3),
    }


def _scenario_results(scenario: Scenario):
    checker = _collision_checker(scenario)
    settings = _path_check_settings(scenario)
    return _grid_results(scenario, checker, settings), checker, settings


def robustness_payload(payload: dict) -> dict:
    """Run the configured robustness experiment with explicit, validated limits."""
    scenario, scenario_id = _scenario_from_payload(payload)
    if scenario.robustness is None:
        raise ValueError(
            f"scenario {scenario_id!r} has no robustness block; nothing to run"
        )
    server_limits = limits()
    settings = scenario.robustness
    if "trials" in payload and payload["trials"] is not None:
        trials = _integer(payload["trials"], "trials")
        if not 1 <= trials <= 10000:
            raise ValueError("trials must be between 1 and 10000")
        if trials > server_limits["max_trials"]:
            raise LimitError(
                f"requested {trials} trials; this server allows at most "
                f"{server_limits['max_trials']} trials per request. Lower the "
                "trial count; the server will not reduce it for you."
            )
        settings = dataclasses.replace(settings, trials=trials)
    if settings.trials > server_limits["max_trials"]:
        raise LimitError(
            f"the scenario asks for {settings.trials} trials; this server allows at "
            f"most {server_limits['max_trials']} trials per request. Enter a lower "
            "trial count to run it here."
        )
    if "seed" in payload and payload["seed"] is not None:
        seed = _integer(payload["seed"], "seed")
        if not 0 <= seed <= 2**32 - 1:
            raise ValueError("seed must be between 0 and 2^32-1")
        settings = dataclasses.replace(settings, seed=seed)
    if "max_placements" in payload and payload["max_placements"] is not None:
        max_placements = _integer(payload["max_placements"], "max_placements")
        if not 1 <= max_placements <= 100:
            raise ValueError("max_placements must be between 1 and 100")
        if max_placements > server_limits["max_robustness_placements"]:
            raise LimitError(
                f"requested {max_placements} placements; this server allows at most "
                f"{server_limits['max_robustness_placements']} per robustness request"
            )
        settings = dataclasses.replace(settings, max_placements=max_placements)
    if "collision" in payload and payload["collision"] is not None:
        if not isinstance(payload["collision"], bool):
            raise ValueError("collision must be true or false")
        if payload["collision"] and scenario.collision is None:
            raise ValueError("this scenario has no collision block to enable")
        settings = dataclasses.replace(settings, collision=payload["collision"])

    results, checker, collision_settings = _scenario_results(scenario)
    comparison: PlacementComparison = run_robustness_comparison(
        _model(scenario),
        scenario.seam,
        results,
        settings=settings,
        part_pose=scenario.part_pose,
        criteria=scenario.criteria,
        tcp_offset=scenario.tcp_offset,
        restarts=scenario.restarts,
        max_joint_jump=np.radians(scenario.path.max_joint_jump_deg),
        seeds_per_layer=scenario.path.seeds_per_layer,
        collision_checker=checker if settings.collision else None,
        collision_settings=(collision_settings if settings.collision else None),
    )
    document = robustness_document(comparison)
    return {
        "scenario": scenario_id,
        "robustness": document,
        "requested": {
            "trials": settings.trials,
            "seed": settings.seed,
            "max_placements": settings.max_placements,
            "collision": bool(settings.collision),
        },
        "limits": server_limits,
        "feasible": sum(1 for result in results if result.feasible),
        "candidates": len(results),
    }


def validation_payload(payload: dict) -> dict:
    """Run the dense continuity check for the scenario's feasible placements."""
    scenario, scenario_id = _scenario_from_payload(payload)
    if scenario.validation is None:
        raise ValueError(
            f"scenario {scenario_id!r} has no validation block; nothing to run"
        )
    server_limits = limits()
    settings = scenario.validation
    if "dense_factor" in payload and payload["dense_factor"] is not None:
        factor = _integer(payload["dense_factor"], "dense_factor")
        if not 2 <= factor <= 20:
            raise ValueError("dense_factor must be between 2 and 20")
        settings = dataclasses.replace(settings, dense_factor=factor)
    if "max_placements" in payload and payload["max_placements"] is not None:
        max_placements = _integer(payload["max_placements"], "max_placements")
        if not 1 <= max_placements <= 100:
            raise ValueError("max_placements must be between 1 and 100")
        if max_placements > server_limits["max_dense_placements"]:
            raise LimitError(
                f"requested {max_placements} placements; this server allows at most "
                f"{server_limits['max_dense_placements']} per dense-check request"
            )
        settings = dataclasses.replace(settings, max_placements=max_placements)
    if settings.max_placements > server_limits["max_dense_placements"]:
        raise LimitError(
            f"the scenario dense-checks up to {settings.max_placements} placements; "
            f"this server allows at most {server_limits['max_dense_placements']}"
        )
    results, checker, collision_settings = _scenario_results(scenario)
    validation = run_dense_validation(
        _model(scenario),
        scenario.seam,
        results,
        settings=settings,
        part_pose=scenario.part_pose,
        criteria=scenario.criteria,
        tcp_offset=scenario.tcp_offset,
        restarts=scenario.restarts,
        max_joint_jump=np.radians(scenario.path.max_joint_jump_deg),
        seeds_per_layer=scenario.path.seeds_per_layer,
        seed=scenario.seed,
        collision_checker=checker,
        collision_settings=collision_settings,
    )
    return {
        "scenario": scenario_id,
        "validation": dense_document(validation),
        "requested": {
            "dense_factor": settings.dense_factor,
            "max_placements": settings.max_placements,
        },
        "limits": server_limits,
    }


def preload() -> None:
    """Load the robot and warm the reach cache before the first request."""
    model = load_robot("ur10e", project_root() / "data" / "robots" / "ur10e")
    max_reach(model)
    if approved_ids():
        first = approved_ids()[0]
        _collision_robot("ur10e", str(project_root()))
        load_approved(first)
