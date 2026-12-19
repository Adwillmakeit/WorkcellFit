"""Engineering workcell model and compiler for custom scenarios.

A custom workcell is described with engineering concepts, not raw world
coordinates for every number:

- a robot model and mounting/search setup;
- a box workpiece with a pose in the world frame;
- box fixtures and obstacles with world poses and collision flags;
- a welding seam defined in 2-D on a named face of the workpiece frame;
- welding angles and tolerances;
- supported evaluation settings.

This module validates that description and compiles it into the existing
scenario YAML schema. The compiled document is passed through
:func:`workcellfit.scenario.parse_scenario`, so custom scenarios use exactly
the same parser, seam model, kinematics, collision, robustness and dense checks
as the bundled scenarios. The engine modules do not import this module.

Coordinate frames
-----------------
World frame
    Metres, right-handed. The robot base search grid and fixture poses use this
    frame. In the browser editor positions are shown in millimetres.
Robot base frame
    ``grid`` base poses in the scenario. The UR10e base +Z axis is vertical for
    the supported floor and custom-pose mountings. Wall/tilted mounting is not
    supported because the base grid stores only x, y, z and yaw.
Workpiece (part) frame
    Origin at the centre of the box. Local +X runs along ``size_mm[0]``,
    +Y along ``size_mm[1]`` and +Z along ``size_mm[2]``. The box is centred on
    this origin. ``workpiece.xyz_mm`` and ``workpiece.rpy_deg`` place this frame
    in the world; the compiled scenario stores the same pose as ``part.pose``.
Seam frame
    Seam points are entered as ``(u, v)`` millimetres on one workpiece face.
    For the top/bottom faces, u is local X and v is local Y. For the +X/-X
    faces, u is local Y and v is local Z. For the +Y/-Y faces, u is local X
    and v is local Z. The outward face normal is the surface normal. Travel
    direction follows waypoint order.
Torch frame
    The engine tool +Z axis points from the torch body into the workpiece.
    With orientation constraints enabled, work and travel angles define that
    axis in the workpiece frame. With them disabled, tool +Z is the inward
    face normal (-surface normal).

Limits: only the UR10e, box workpieces, box fixtures, planar seams on one
axis-aligned face of the workpiece, and the existing engine options are
supported. This is a screening tool, not a CAD or welding-code validator.
"""

from __future__ import annotations

import base64
import binascii
import json
import math
import re
from dataclasses import dataclass
from typing import Any

import numpy as np
import yaml

from workcellfit.collision import make_box
from workcellfit.collision.geometry import transform_vertices
from workcellfit.processes.welding import angles_from_axes
from workcellfit.robots.catalog import AVAILABLE
from workcellfit.scenario import Scenario, ScenarioError, parse_scenario
from workcellfit.transform import rpy_from_matrix, transform

SCHEMA_VERSION = 1
MAX_GRID_CANDIDATES = 5000
MAX_FIXTURES = 8
MAX_WAYPOINTS = 200
NAME_CHARS = set("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._-")
FIXTURE_NAME_CHARS = NAME_CHARS | {" "}
META_PREFIX = "# workcellfit-workcell-v1: "
MAX_EXPORT_CHARS = 100_000

# face -> (outward normal, u axis, v axis, fixed axis)
FACES: dict[str, tuple[tuple[float, float, float], str, str, str]] = {
    "top": ((0.0, 0.0, 1.0), "x", "y", "z"),
    "bottom": ((0.0, 0.0, -1.0), "x", "y", "z"),
    "right": ((1.0, 0.0, 0.0), "y", "z", "x"),
    "left": ((-1.0, 0.0, 0.0), "y", "z", "x"),
    "back": ((0.0, 1.0, 0.0), "x", "z", "y"),
    "front": ((0.0, -1.0, 0.0), "x", "z", "y"),
}
FACE_LABELS = {
    "top": "+Z face (top)",
    "bottom": "-Z face (bottom)",
    "right": "+X face (right)",
    "left": "-X face (left)",
    "back": "+Y face (back)",
    "front": "-Y face (front)",
}
AXIS_INDEX = {"x": 0, "y": 1, "z": 2}


class WorkcellError(ValueError):
    """The workcell description is malformed or asks for unsupported geometry."""


# ------------------------------------------------------------------ validation helpers


def _mapping(
    value: Any,
    where: str,
    *,
    required: tuple[str, ...] = (),
    optional: tuple[str, ...] = (),
) -> dict:
    if value is None:
        value = {}
    if not isinstance(value, dict):
        raise WorkcellError(f"{where} must be a mapping")
    unknown = sorted(set(value) - set(required) - set(optional))
    if unknown:
        raise WorkcellError(f"{where}: unknown key(s) {', '.join(unknown)}")
    missing = [key for key in required if key not in value]
    if missing:
        raise WorkcellError(f"{where}: missing key(s) {', '.join(missing)}")
    return value


def _number(value: Any, where: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise WorkcellError(f"{where} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise WorkcellError(f"{where} must be finite")
    return number


def _integer(value: Any, where: str, low: int, high: int) -> int:
    number = _number(value, where)
    if number != int(number):
        raise WorkcellError(f"{where} must be a whole number")
    number = int(number)
    if not low <= number <= high:
        raise WorkcellError(f"{where} must be between {low} and {high}")
    return number


def _boolean(value: Any, where: str) -> bool:
    if not isinstance(value, bool):
        raise WorkcellError(f"{where} must be true or false")
    return value


def _tuple_numbers(value: Any, where: str, size: int) -> tuple[float, ...]:
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise WorkcellError(f"{where} must be a list of {size} numbers")
    return tuple(_number(item, f"{where}[{index}]") for index, item in enumerate(value))


def _pair(value: Any, where: str) -> tuple[float, float]:
    low, high = _tuple_numbers(value, where, 2)
    if low > high:
        raise WorkcellError(f"{where} lower bound exceeds upper bound")
    return (low, high)


def _positive_tuple(value: Any, where: str, size: int = 3) -> tuple[float, ...]:
    numbers = _tuple_numbers(value, where, size)
    if any(number <= 0.0 for number in numbers):
        raise WorkcellError(f"{where} must be positive")
    return numbers


def _nonnegative_tuple(value: Any, where: str, size: int = 3) -> tuple[float, ...]:
    numbers = _tuple_numbers(value, where, size)
    if any(number < 0.0 for number in numbers):
        raise WorkcellError(f"{where} must be zero or positive")
    return numbers


def _workpiece_name(value: Any, where: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise WorkcellError(f"{where} must be a non-empty string")
    name = value.strip()
    if len(name) > 64:
        raise WorkcellError(f"{where} must be at most 64 characters")
    if set(name) - FIXTURE_NAME_CHARS:
        raise WorkcellError(
            f"{where} may only use letters, digits, spaces, '.', '_' and '-'"
        )
    return name


def _inputs(value: Any) -> dict:
    if not isinstance(value, dict):
        raise WorkcellError("workcell must be a mapping")
    return value


# ------------------------------------------------------------------ normalization


def normalize_workcell(data: Any) -> dict:
    """Validate a workcell mapping and return the canonical, JSON-safe source."""
    raw = _inputs(data)
    spec = _mapping(
        raw,
        "workcell",
        optional=(
            "schema_version",
            "name",
            "robot",
            "workpiece",
            "fixtures",
            "seam",
            "collision",
            "evaluation",
        ),
    )
    version = _integer(spec.get("schema_version", SCHEMA_VERSION), "schema_version", 1, 1)

    name = spec.get("name", "custom_workcell")
    if not isinstance(name, str) or not name:
        raise WorkcellError("name must be a non-empty string")
    if len(name) > 64:
        raise WorkcellError("name must be at most 64 characters")
    if set(name) - NAME_CHARS:
        raise WorkcellError("name may only use letters, digits, '.', '_' and '-'")

    robot = _normalize_robot(spec.get("robot"))
    workpiece = _normalize_workpiece(spec.get("workpiece"))
    fixtures = _normalize_fixtures(spec.get("fixtures", []), workpiece)
    seam = _normalize_seam(spec.get("seam"), workpiece)
    collision = _normalize_collision(spec.get("collision"))
    evaluation = _normalize_evaluation(spec.get("evaluation"))
    return {
        "schema_version": version,
        "name": name,
        "robot": robot,
        "workpiece": workpiece,
        "fixtures": fixtures,
        "seam": seam,
        "collision": collision,
        "evaluation": evaluation,
    }


def _normalize_robot(value: Any) -> dict:
    spec = _mapping(
        value,
        "robot",
        optional=(
            "model",
            "mounting",
            "search",
            "fixed_pose",
            "step_mm",
            "step_yaw_deg",
            "tcp_offset_mm",
        ),
    )
    model = spec.get("model", "ur10e")
    if not isinstance(model, str) or model not in AVAILABLE:
        raise WorkcellError(
            f"robot.model: unsupported robot {model!r}; supported: {', '.join(AVAILABLE)}"
        )
    mounting = spec.get("mounting", "floor")
    if mounting not in ("floor", "wall", "custom_pose"):
        raise WorkcellError(
            "robot.mounting must be 'floor', 'wall' or 'custom_pose'"
        )
    search_raw = _mapping(
        spec.get("search"),
        "robot.search",
        optional=(
            "x_mm",
            "y_mm",
            "z_mm",
            "yaw_deg",
            "step_mm",
            "step_yaw_deg",
        ),
    )
    x = _pair(search_raw.get("x_mm", [-150.0, 150.0]), "robot.search.x_mm")
    y = _pair(search_raw.get("y_mm", [-150.0, 150.0]), "robot.search.y_mm")
    z = _pair(search_raw.get("z_mm", [0.0, 0.0]), "robot.search.z_mm")
    yaw = _pair(search_raw.get("yaw_deg", [0.0, 0.0]), "robot.search.yaw_deg")
    step_mm = _number(
        spec.get("step_mm", search_raw.get("step_mm", 75.0)), "robot.step_mm"
    )
    step_yaw = _number(
        spec.get("step_yaw_deg", search_raw.get("step_yaw_deg", 15.0)),
        "robot.step_yaw_deg",
    )
    if step_mm <= 0.0:
        raise WorkcellError("robot.step_mm must be positive")
    if step_yaw <= 0.0:
        raise WorkcellError("robot.step_yaw_deg must be positive")
    for label, pair in (("x_mm", x), ("y_mm", y), ("z_mm", z), ("yaw_deg", yaw)):
        if max(abs(pair[0]), abs(pair[1])) > 10000.0:
            raise WorkcellError(f"robot.search.{label} must stay within +/- 10000 mm or deg")
    if mounting == "floor" and z[0] < 0.0:
        raise WorkcellError(
            "robot.search.z_mm must be zero or positive for a floor mounting"
        )

    fixed_raw = _mapping(
        spec.get("fixed_pose"),
        "robot.fixed_pose",
        optional=("x_mm", "y_mm", "z_mm", "yaw_deg"),
    )
    fixed = {
        "x_mm": _number(fixed_raw.get("x_mm", 0.0), "robot.fixed_pose.x_mm"),
        "y_mm": _number(fixed_raw.get("y_mm", 0.0), "robot.fixed_pose.y_mm"),
        "z_mm": _number(fixed_raw.get("z_mm", 0.0), "robot.fixed_pose.z_mm"),
        "yaw_deg": _number(fixed_raw.get("yaw_deg", 0.0), "robot.fixed_pose.yaw_deg"),
    }
    if any(abs(number) > 10000.0 for number in fixed.values()):
        raise WorkcellError("robot.fixed_pose values must stay within +/- 10000 mm or deg")
    if mounting == "floor":
        count = _grid_count(x, y, z, yaw, step_mm, step_yaw)
    else:
        count = 1
    if count > MAX_GRID_CANDIDATES:
        raise WorkcellError(
            f"robot placement grid has {count} candidates; the workcell limit is "
            f"{MAX_GRID_CANDIDATES}. Increase the step or narrow the bounds."
        )
    tcp = _tuple_numbers(spec.get("tcp_offset_mm", [0.0, 0.0, 0.0]), "robot.tcp_offset_mm", 3)
    return {
        "model": model,
        "mounting": mounting,
        "search": {
            "x_mm": list(x),
            "y_mm": list(y),
            "z_mm": list(z),
            "yaw_deg": list(yaw),
            "step_mm": step_mm,
            "step_yaw_deg": step_yaw,
        },
        "fixed_pose": fixed,
        "tcp_offset_mm": list(tcp),
    }


def _axis_values(bounds: tuple[float, float], step: float) -> list[float]:
    low, high = bounds
    count = int(math.floor((high - low) / step + 1e-9)) + 1
    return [low + index * step for index in range(count)]


def _grid_count(x, y, z, yaw, step_mm, step_yaw) -> int:
    return (
        len(_axis_values(x, step_mm))
        * len(_axis_values(y, step_mm))
        * len(_axis_values(z, step_mm))
        * len(_axis_values(yaw, step_yaw))
    )


def _normalize_workpiece(value: Any) -> dict:
    spec = _mapping(
        value,
        "workpiece",
        optional=(
            "name",
            "size_mm",
            "xyz_mm",
            "rpy_deg",
            "in_collision",
            "allow_tool_contact",
        ),
    )
    name = _workpiece_name(spec.get("name", "workpiece"), "workpiece.name")
    size = _positive_tuple(spec.get("size_mm", [260.0, 160.0, 40.0]), "workpiece.size_mm")
    if any(number > 5000.0 for number in size):
        raise WorkcellError("workpiece.size_mm must be at most 5000 mm on each axis")
    xyz = _tuple_numbers(spec.get("xyz_mm", [550.0, 0.0, 300.0]), "workpiece.xyz_mm", 3)
    rpy = _tuple_numbers(spec.get("rpy_deg", [0.0, 0.0, 0.0]), "workpiece.rpy_deg", 3)
    return {
        "name": name,
        "size_mm": list(size),
        "xyz_mm": list(xyz),
        "rpy_deg": list(rpy),
        "in_collision": _boolean(spec.get("in_collision", True), "workpiece.in_collision"),
        "allow_tool_contact": _boolean(
            spec.get("allow_tool_contact", True), "workpiece.allow_tool_contact"
        ),
    }


def _normalize_fixtures(value: Any, workpiece: dict) -> list[dict]:
    if not isinstance(value, list):
        raise WorkcellError("fixtures must be a list")
    if len(value) > MAX_FIXTURES:
        raise WorkcellError(f"fixtures: at most {MAX_FIXTURES} fixtures are supported")
    normalized: list[dict] = []
    seen: set[str] = set()
    for index, item in enumerate(value):
        where = f"fixtures[{index}]"
        spec = _mapping(
            item,
            where,
            optional=(
                "name",
                "kind",
                "size_mm",
                "xyz_mm",
                "rpy_deg",
                "in_collision",
                "allow_tool_contact",
            ),
        )
        name = _workpiece_name(spec.get("name", f"fixture_{index + 1}"), f"{where}.name")
        if name.lower() == "workpiece":
            raise WorkcellError(f"{where}.name: 'workpiece' is reserved for the workpiece")
        if name.lower() in seen:
            raise WorkcellError(f"{where}.name: duplicate object name {name!r}")
        seen.add(name.lower())
        kind = spec.get("kind", "fixture")
        if kind not in ("fixture", "obstacle"):
            raise WorkcellError(f"{where}.kind must be 'fixture' or 'obstacle'")
        size = _positive_tuple(spec.get("size_mm", [100.0, 100.0, 100.0]), f"{where}.size_mm")
        if any(number > 5000.0 for number in size):
            raise WorkcellError(f"{where}.size_mm must be at most 5000 mm on each axis")
        xyz = _tuple_numbers(spec.get("xyz_mm", [0.0, 0.0, 0.0]), f"{where}.xyz_mm", 3)
        rpy = _tuple_numbers(spec.get("rpy_deg", [0.0, 0.0, 0.0]), f"{where}.rpy_deg", 3)
        normalized.append(
            {
                "name": name,
                "kind": kind,
                "size_mm": list(size),
                "xyz_mm": list(xyz),
                "rpy_deg": list(rpy),
                "in_collision": _boolean(
                    spec.get("in_collision", True), f"{where}.in_collision"
                ),
                "allow_tool_contact": _boolean(
                    spec.get("allow_tool_contact", False),
                    f"{where}.allow_tool_contact",
                ),
            }
        )
    return normalized


def _normalize_seam(value: Any, workpiece: dict) -> dict:
    spec = _mapping(
        value,
        "seam",
        optional=(
            "mode",
            "face",
            "points_mm",
            "orientation_enabled",
            "work_angle_deg",
            "travel_angle_deg",
            "work_tolerance_deg",
            "travel_tolerance_deg",
            "angle_step_deg",
            "spin_samples",
        ),
    )
    mode = spec.get("mode", "straight")
    if mode not in ("straight", "multi"):
        raise WorkcellError("seam.mode must be 'straight' or 'multi'")
    face = spec.get("face", "top")
    if face not in FACES:
        raise WorkcellError(
            f"seam.face must be one of: {', '.join(FACES)}"
        )
    raw_points = spec.get("points_mm", [[-100.0, 0.0], [100.0, 0.0]])
    if not isinstance(raw_points, list):
        raise WorkcellError("seam.points_mm must be a list of [u, v] pairs")
    if not 2 <= len(raw_points) <= MAX_WAYPOINTS:
        raise WorkcellError(f"seam.points_mm must list between 2 and {MAX_WAYPOINTS} points")
    if mode == "straight" and len(raw_points) != 2:
        raise WorkcellError("a straight seam must have exactly two points")
    points = [_tuple_numbers(point, f"seam.points_mm[{index}]", 2) for index, point in enumerate(raw_points)]
    _validate_seam_points(face, workpiece["size_mm"], points)

    orientation = _boolean(
        spec.get("orientation_enabled", True), "seam.orientation_enabled"
    )
    work = _number(spec.get("work_angle_deg", 10.0), "seam.work_angle_deg")
    travel = _number(spec.get("travel_angle_deg", 10.0), "seam.travel_angle_deg")
    work_tol = _number(spec.get("work_tolerance_deg", 3.0), "seam.work_tolerance_deg")
    travel_tol = _number(
        spec.get("travel_tolerance_deg", 3.0), "seam.travel_tolerance_deg"
    )
    if abs(work) >= 90.0 or abs(travel) >= 90.0:
        raise WorkcellError("work and travel angles must stay inside (-90, 90) degrees")
    if work_tol < 0.0 or travel_tol < 0.0:
        raise WorkcellError("work and travel tolerances must be zero or positive")
    if abs(work) + work_tol >= 90.0 or abs(travel) + travel_tol >= 90.0:
        raise WorkcellError("angle plus tolerance must stay inside (-90, 90) degrees")
    raw_step = spec.get("angle_step_deg", 3.0)
    step = None if raw_step is None else _number(raw_step, "seam.angle_step_deg")
    if step is not None and (step <= 0.0 or step > 45.0):
        raise WorkcellError("seam.angle_step_deg must be in (0, 45] or null")
    return {
        "mode": mode,
        "face": face,
        "points_mm": [list(point) for point in points],
        "orientation_enabled": orientation,
        "work_angle_deg": work,
        "travel_angle_deg": travel,
        "work_tolerance_deg": work_tol,
        "travel_tolerance_deg": travel_tol,
        "angle_step_deg": step,
        "spin_samples": _integer(spec.get("spin_samples", 4), "seam.spin_samples", 1, 72),
    }


def _validate_seam_points(
    face: str, size_mm: list[float], points: list[tuple[float, float]]
) -> None:
    _, u_axis, v_axis, _ = FACES[face]
    half_u = size_mm[AXIS_INDEX[u_axis]] / 2.0
    half_v = size_mm[AXIS_INDEX[v_axis]] / 2.0
    tolerance = 1e-6
    for index, (u, v) in enumerate(points):
        if abs(u) > half_u + tolerance or abs(v) > half_v + tolerance:
            raise WorkcellError(
                f"seam.points_mm[{index}] lies outside the {face} face "
                f"(u range +/- {half_u:g} mm, v range +/- {half_v:g} mm)"
            )
    for index in range(len(points) - 1):
        step = math.hypot(
            points[index + 1][0] - points[index][0],
            points[index + 1][1] - points[index][1],
        )
        if step < 1e-3:
            raise WorkcellError(
                f"seam.points_mm[{index}] and [{index + 1}] are too close; "
                "each segment must be at least 0.001 mm"
            )


def _normalize_collision(value: Any) -> dict:
    spec = _mapping(
        value,
        "collision",
        optional=(
            "enabled",
            "self_collision",
            "resolution_rad",
            "adaptive",
            "min_resolution_rad",
            "max_samples",
            "max_refinements",
            "clearance_threshold_mm",
        ),
    )
    resolution = _number(spec.get("resolution_rad", 0.05), "collision.resolution_rad")
    minimum = _number(
        spec.get("min_resolution_rad", 0.01), "collision.min_resolution_rad"
    )
    if not 0.0 < resolution <= math.pi:
        raise WorkcellError("collision.resolution_rad must be in (0, pi]")
    if not 0.0 < minimum <= resolution:
        raise WorkcellError(
            "collision.min_resolution_rad must be in (0, resolution_rad]"
        )
    clearance = _number(
        spec.get("clearance_threshold_mm", 20.0), "collision.clearance_threshold_mm"
    )
    if not 0.0 <= clearance <= 1000.0:
        raise WorkcellError("collision.clearance_threshold_mm must be in [0, 1000]")
    return {
        "enabled": _boolean(spec.get("enabled", True), "collision.enabled"),
        "self_collision": _boolean(
            spec.get("self_collision", True), "collision.self_collision"
        ),
        "resolution_rad": resolution,
        "adaptive": _boolean(spec.get("adaptive", True), "collision.adaptive"),
        "min_resolution_rad": minimum,
        "max_samples": _integer(
            spec.get("max_samples", 20), "collision.max_samples", 1, 200
        ),
        "max_refinements": _integer(
            spec.get("max_refinements", 4), "collision.max_refinements", 0, 8
        ),
        "clearance_threshold_mm": clearance,
    }


def _normalize_evaluation(value: Any) -> dict:
    spec = _mapping(
        value,
        "evaluation",
        optional=(
            "joint_limit_margin",
            "restarts",
            "seed",
            "path_enabled",
            "max_joint_jump_deg",
            "seeds_per_layer",
            "robustness_enabled",
            "robustness_trials",
            "robustness_seed",
            "robustness_required_success_rate",
            "robustness_max_placements",
            "robustness_collision",
            "robustness_base_xyz_mm",
            "robustness_base_rpy_deg",
            "robustness_part_xyz_mm",
            "robustness_part_rpy_deg",
            "dense_enabled",
            "dense_factor",
            "dense_max_placements",
            "max_tool_deviation_mm",
        ),
    )
    margin = _number(spec.get("joint_limit_margin", 0.05), "evaluation.joint_limit_margin")
    if not 0.0 <= margin < 0.5:
        raise WorkcellError("evaluation.joint_limit_margin must be in [0, 0.5)")
    jump = _number(
        spec.get("max_joint_jump_deg", 40.0), "evaluation.max_joint_jump_deg"
    )
    if not 0.0 < jump <= 180.0:
        raise WorkcellError("evaluation.max_joint_jump_deg must be in (0, 180]")
    raw_rate = spec.get("robustness_required_success_rate", 0.95)
    rate = _number(raw_rate, "evaluation.robustness_required_success_rate")
    if not 0.0 <= rate <= 1.0:
        raise WorkcellError(
            "evaluation.robustness_required_success_rate must be in [0, 1]"
        )
    raw_deviation = spec.get("max_tool_deviation_mm")
    deviation = (
        None
        if raw_deviation is None
        else _number(raw_deviation, "evaluation.max_tool_deviation_mm")
    )
    if deviation is not None and not 0.0 < deviation <= 1000.0:
        raise WorkcellError("evaluation.max_tool_deviation_mm must be in (0, 1000] or null")
    return {
        "joint_limit_margin": margin,
        "restarts": _integer(spec.get("restarts", 2), "evaluation.restarts", 1, 12),
        "seed": _integer(spec.get("seed", 0), "evaluation.seed", 0, 2**32 - 1),
        "path_enabled": _boolean(spec.get("path_enabled", True), "evaluation.path_enabled"),
        "max_joint_jump_deg": jump,
        "seeds_per_layer": _integer(
            spec.get("seeds_per_layer", 2), "evaluation.seeds_per_layer", 0, 6
        ),
        "robustness_enabled": _boolean(
            spec.get("robustness_enabled", False), "evaluation.robustness_enabled"
        ),
        "robustness_trials": _integer(
            spec.get("robustness_trials", 20), "evaluation.robustness_trials", 1, 10000
        ),
        "robustness_seed": _integer(
            spec.get("robustness_seed", 0), "evaluation.robustness_seed", 0, 2**32 - 1
        ),
        "robustness_required_success_rate": rate,
        "robustness_max_placements": _integer(
            spec.get("robustness_max_placements", 1),
            "evaluation.robustness_max_placements",
            1,
            100,
        ),
        "robustness_collision": _boolean(
            spec.get("robustness_collision", False), "evaluation.robustness_collision"
        ),
        "robustness_base_xyz_mm": list(
            _nonnegative_tuple(
                spec.get("robustness_base_xyz_mm", [2.0, 2.0, 0.0]),
                "evaluation.robustness_base_xyz_mm",
            )
        ),
        "robustness_base_rpy_deg": list(
            _nonnegative_tuple(
                spec.get("robustness_base_rpy_deg", [0.0, 0.0, 1.0]),
                "evaluation.robustness_base_rpy_deg",
            )
        ),
        "robustness_part_xyz_mm": list(
            _nonnegative_tuple(
                spec.get("robustness_part_xyz_mm", [1.0, 1.0, 0.0]),
                "evaluation.robustness_part_xyz_mm",
            )
        ),
        "robustness_part_rpy_deg": list(
            _nonnegative_tuple(
                spec.get("robustness_part_rpy_deg", [0.0, 0.0, 0.0]),
                "evaluation.robustness_part_rpy_deg",
            )
        ),
        "dense_enabled": _boolean(
            spec.get("dense_enabled", False), "evaluation.dense_enabled"
        ),
        "dense_factor": _integer(
            spec.get("dense_factor", 2), "evaluation.dense_factor", 2, 20
        ),
        "dense_max_placements": _integer(
            spec.get("dense_max_placements", 1),
            "evaluation.dense_max_placements",
            1,
            100,
        ),
        "max_tool_deviation_mm": deviation,
    }


# ------------------------------------------------------------------ geometry


def face_frame(workpiece: dict, seam: dict) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Outward normal, u axis and v axis of the seam face in the part frame."""
    normal, u_axis, v_axis, _ = FACES[seam["face"]]
    return (
        np.array(normal, dtype=float),
        np.eye(3)[AXIS_INDEX[u_axis]],
        np.eye(3)[AXIS_INDEX[v_axis]],
    )


def seam_points_part_m(workpiece: dict, seam: dict) -> np.ndarray:
    """Seam waypoints in the workpiece (part) frame, metres, shape ``(N, 3)``."""
    normal, _, _, fixed_axis = FACES[seam["face"]]
    size_m = np.asarray(workpiece["size_mm"], dtype=float) / 1000.0
    fixed_index = AXIS_INDEX[fixed_axis]
    points: list[np.ndarray] = []
    for u_mm, v_mm in seam["points_mm"]:
        # Map the two face coordinates onto the two free local axes.
        _, u_name, v_name, _ = FACES[seam["face"]]
        u_value = u_mm / 1000.0
        v_value = v_mm / 1000.0
        point = np.zeros(3)
        point[AXIS_INDEX[u_name]] = u_value
        point[AXIS_INDEX[v_name]] = v_value
        point[fixed_index] = math.copysign(size_m[fixed_index] / 2.0, normal[fixed_index])
        points.append(point)
    return np.array(points)


def workpiece_pose_matrix(workpiece: dict) -> np.ndarray:
    """World transform of the workpiece frame."""
    xyz = np.asarray(workpiece["xyz_mm"], dtype=float) / 1000.0
    rpy = np.radians(np.asarray(workpiece["rpy_deg"], dtype=float))
    return transform(xyz, rpy)


def _unit(values: tuple[float, float, float]) -> np.ndarray:
    vector = np.asarray(values, dtype=float)
    length = float(np.linalg.norm(vector))
    if length < 1e-12:
        raise WorkcellError("vector must be non-zero")
    return vector / length


# ------------------------------------------------------------------ compiler


@dataclass(frozen=True, eq=False)
class CompiledWorkcell:
    """Validated source, compiled scenario document and parsed engine scenario."""

    workcell: dict
    document: dict
    scenario: Scenario

    @property
    def candidate_count(self) -> int:
        return int(self.scenario.grid.count)


def compile_workcell(data: Any) -> CompiledWorkcell:
    """Validate a workcell and compile it through the normal scenario parser."""
    workcell = normalize_workcell(data)
    document = scenario_document(workcell)
    try:
        scenario = parse_scenario(document)
    except ScenarioError as exc:
        raise WorkcellError(f"compiled scenario is invalid: {exc}") from None
    return CompiledWorkcell(workcell=workcell, document=document, scenario=scenario)


def scenario_document(workcell: dict) -> dict:
    """Build an existing-schema scenario mapping from a normalized workcell."""
    robot = workcell["robot"]
    workpiece = workcell["workpiece"]
    seam = workcell["seam"]
    collision = workcell["collision"]
    evaluation = workcell["evaluation"]
    if robot["mounting"] == "wall":
        raise WorkcellError(
            "wall mounting is not supported: the current base grid stores only x, y, z "
            "and yaw, so a tilted base +Z axis cannot be represented. Wall mounting is "
            "not validated. Use floor or custom_pose."
        )
    if robot["mounting"] == "custom_pose":
        fixed = robot["fixed_pose"]
        grid = {
            "x_m": [_metres(fixed["x_mm"]), _metres(fixed["x_mm"])],
            "y_m": [_metres(fixed["y_mm"]), _metres(fixed["y_mm"])],
            "z_m": [_metres(fixed["z_mm"]), _metres(fixed["z_mm"])],
            "yaw_deg": [_degrees(fixed["yaw_deg"]), _degrees(fixed["yaw_deg"])],
        }
    else:
        search = robot["search"]
        grid = {
            "x_m": [_metres(search["x_mm"][0]), _metres(search["x_mm"][1])],
            "y_m": [_metres(search["y_mm"][0]), _metres(search["y_mm"][1])],
            "z_m": [_metres(search["z_mm"][0]), _metres(search["z_mm"][1])],
            "yaw_deg": [
                _degrees(search["yaw_deg"][0]),
                _degrees(search["yaw_deg"][1]),
            ],
        }
    search_doc = {
        **grid,
        "step_m": _metres(robot["search"]["step_mm"]),
        "step_yaw_deg": _degrees(robot["search"]["step_yaw_deg"]),
    }

    pose = {
        "xyz": [_metres(value) for value in workpiece["xyz_mm"]],
        "rpy_deg": [_degrees(value) for value in workpiece["rpy_deg"]],
    }
    local_points = seam_points_part_m(workpiece, seam)
    seam_doc: dict[str, Any] = {
        "waypoints_m": [
            [_metres_value(value) for value in point] for point in local_points
        ],
        "spin_samples": seam["spin_samples"],
    }
    process_doc = None
    if seam["orientation_enabled"]:
        process_doc = {
            "type": "welding",
            "surface_normal": list(FACES[seam["face"]][0]),
            "work_angle_deg": seam["work_angle_deg"],
            "travel_angle_deg": seam["travel_angle_deg"],
            "work_angle_tolerance_deg": seam["work_tolerance_deg"],
            "travel_angle_tolerance_deg": seam["travel_tolerance_deg"],
        }
        if seam["angle_step_deg"] is not None:
            process_doc["angle_step_deg"] = seam["angle_step_deg"]
    else:
        # No process constraint: tool +Z is the inward face normal in part frame.
        normal, _, _, _ = FACES[seam["face"]]
        seam_doc["torch_axis"] = [float(-value) for value in normal]

    document: dict[str, Any] = {
        "name": workcell["name"],
        "robot": robot["model"],
        "tool": {"tcp_offset_m": [_metres(value) for value in robot["tcp_offset_mm"]]},
        "part": {"pose": pose},
        "seam": seam_doc,
        "search": search_doc,
        "criteria": {
            "required_waypoint_pass_rate": 1.0,
            "joint_limit_margin": _clean(evaluation["joint_limit_margin"]),
        },
        "run": {
            "seed": evaluation["seed"],
            "restarts": evaluation["restarts"],
        },
    }
    if process_doc is not None:
        document["process"] = process_doc

    if evaluation["path_enabled"]:
        document["path"] = {
            "max_joint_jump_deg": evaluation["max_joint_jump_deg"],
            "seeds_per_layer": evaluation["seeds_per_layer"],
        }
    elif evaluation["robustness_enabled"] or evaluation["dense_enabled"]:
        raise WorkcellError(
            "robustness and dense validation need path continuity: enable path "
            "continuity before enabling them"
        )

    if collision["enabled"]:
        fixtures = []
        if workpiece["in_collision"]:
            fixtures.append(
                {
                    "name": "workpiece",
                    "size_m": [_metres(value) for value in workpiece["size_mm"]],
                    "xyz": [_metres(value) for value in workpiece["xyz_mm"]],
                    "rpy_deg": [_degrees(value) for value in workpiece["rpy_deg"]],
                    "allow_tool_contact": workpiece["allow_tool_contact"],
                }
            )
        for fixture in workcell["fixtures"]:
            if not fixture["in_collision"]:
                continue
            fixtures.append(
                {
                    "name": fixture["name"],
                    "size_m": [_metres(value) for value in fixture["size_mm"]],
                    "xyz": [_metres(value) for value in fixture["xyz_mm"]],
                    "rpy_deg": [_degrees(value) for value in fixture["rpy_deg"]],
                    "allow_tool_contact": fixture["allow_tool_contact"],
                }
            )
        document["collision"] = {
            "self_collision": collision["self_collision"],
            "fixtures": fixtures,
            "resolution_rad": collision["resolution_rad"],
            "adaptive": collision["adaptive"],
            "min_resolution_rad": collision["min_resolution_rad"],
            "max_samples": collision["max_samples"],
            "max_refinements": collision["max_refinements"],
            "clearance_threshold_m": _metres(collision["clearance_threshold_mm"]),
        }

    if evaluation["robustness_enabled"]:
        if evaluation["robustness_collision"] and not collision["enabled"]:
            raise WorkcellError(
                "robustness collision is enabled but collision screening is off: "
                "enable collision screening or turn off collision in robustness"
            )
        base_xyz = evaluation["robustness_base_xyz_mm"]
        base_rpy = evaluation["robustness_base_rpy_deg"]
        part_xyz = evaluation["robustness_part_xyz_mm"]
        part_rpy = evaluation["robustness_part_rpy_deg"]
        document["robustness"] = {
            "trials": evaluation["robustness_trials"],
            "seed": evaluation["robustness_seed"],
            "required_success_rate": evaluation["robustness_required_success_rate"],
            "max_placements": evaluation["robustness_max_placements"],
            "collision": evaluation["robustness_collision"],
            "base": {
                "xyz_m": [
                    [-_metres(value), _metres(value)] for value in base_xyz
                ],
                "rpy_deg": [
                    [-_degrees(value), _degrees(value)] for value in base_rpy
                ],
            },
            "part": {
                "xyz_m": [
                    [-_metres(value), _metres(value)] for value in part_xyz
                ],
                "rpy_deg": [
                    [-_degrees(value), _degrees(value)] for value in part_rpy
                ],
            },
        }

    if evaluation["dense_enabled"]:
        document["validation"] = {
            "dense_factor": evaluation["dense_factor"],
            "max_placements": evaluation["dense_max_placements"],
        }
        if evaluation["max_tool_deviation_mm"] is not None:
            document["validation"]["max_tool_deviation_m"] = _metres(
                evaluation["max_tool_deviation_mm"]
            )
    return document


def _clean(value: float, digits: int = 12) -> float:
    number = round(float(value), digits)
    return 0.0 if number == 0.0 else number


def _metres(value_mm: float) -> float:
    return _clean(float(value_mm) / 1000.0, 9)


def _metres_value(value_m: float) -> float:
    return _clean(float(value_m), 9)


def _degrees(value: float) -> float:
    return _clean(float(value), 6)


# ------------------------------------------------------------------ export and reload


def export_yaml(data: Any) -> str:
    """Return canonical scenario YAML plus a metadata comment for safe reload."""
    compiled = compile_workcell(data)
    source = json.dumps(
        compiled.workcell,
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=True,
    )
    token = base64.b64encode(source.encode("utf-8")).decode("ascii")
    body = yaml.safe_dump(compiled.document, sort_keys=False, allow_unicode=True)
    return (
        "# WorkcellFit custom workcell export.\n"
        "# The YAML below is the compiled scenario and passes the normal scenario parser.\n"
        "# Run it with: python -m workcellfit <this-file>.yaml --out results\n"
        "# Reload it in the WorkcellFit browser editor with Import YAML.\n"
        f"{META_PREFIX}{token}\n"
        f"{body}"
    )


def parse_exported_yaml(text: str) -> CompiledWorkcell:
    """Safely validate an exported workcell YAML and restore its editor source.

    The YAML is read with ``yaml.safe_load`` only. The scenario must pass
    :func:`workcellfit.scenario.parse_scenario`, and any embedded workcell
    metadata must compile back to the same scenario values. No server path is
    read and no arbitrary Python object is constructed.
    """
    if not isinstance(text, str) or not text.strip():
        raise WorkcellError("YAML text is empty")
    if len(text) > MAX_EXPORT_CHARS:
        raise WorkcellError(
            f"YAML text is too large; the limit is {MAX_EXPORT_CHARS} characters"
        )
    try:
        document = yaml.safe_load(text)
    except yaml.YAMLError as exc:
        raise WorkcellError(f"not valid YAML: {exc}") from None
    if not isinstance(document, dict):
        raise WorkcellError("exported YAML must contain a mapping at the top level")
    try:
        parse_scenario(document)
    except ScenarioError as exc:
        raise WorkcellError(f"scenario YAML is invalid: {exc}") from None

    match = re.search(rf"^{re.escape(META_PREFIX)}([A-Za-z0-9+/=]+)\s*$", text, re.M)
    if match is None:
        raise WorkcellError(
            "this YAML has no WorkcellFit custom-workcell metadata; only YAML files "
            "exported by the custom workcell editor can be reloaded here"
        )
    try:
        decoded = base64.b64decode(match.group(1), validate=True).decode("utf-8")
        source = json.loads(decoded)
    except (binascii.Error, UnicodeDecodeError, json.JSONDecodeError):
        raise WorkcellError("the custom-workcell metadata is not valid") from None
    compiled = compile_workcell(source)
    if not _documents_match(compiled.document, document):
        raise WorkcellError(
            "the scenario YAML does not match its custom-workcell metadata; "
            "edit and export the workcell in the editor instead"
        )
    return CompiledWorkcell(
        workcell=compiled.workcell,
        document=compiled.document,
        scenario=compiled.scenario,
    )


def _documents_match(left: Any, right: Any) -> bool:
    if isinstance(left, bool) or isinstance(right, bool):
        return type(left) is type(right) and left == right
    if isinstance(left, (int, float)) and isinstance(right, (int, float)):
        return abs(float(left) - float(right)) <= 1e-7 * max(
            1.0, abs(float(left)), abs(float(right))
        )
    if isinstance(left, dict) and isinstance(right, dict):
        return set(left) == set(right) and all(
            _documents_match(left[key], right[key]) for key in left
        )
    if isinstance(left, (list, tuple)) and isinstance(right, (list, tuple)):
        return len(left) == len(right) and all(
            _documents_match(a, b) for a, b in zip(left, right)
        )
    return type(left) is type(right) and left == right


# ------------------------------------------------------------------ preview geometry


def _outline_2d(vertices: np.ndarray, columns: tuple[int, int]) -> list[list[float]]:
    """Convex outline projected on two world axes, rounded for display."""
    points = sorted(
        {
            (round(float(row[columns[0]]), 6), round(float(row[columns[1]]), 6))
            for row in vertices
        }
    )
    if len(points) <= 1:
        return [list(point) for point in points]

    def cross(origin, a, b):
        return (a[0] - origin[0]) * (b[1] - origin[1]) - (a[1] - origin[1]) * (
            b[0] - origin[0]
        )

    lower: list[tuple[float, float]] = []
    for point in points:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    upper: list[tuple[float, float]] = []
    for point in reversed(points):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    hull = lower[:-1] + upper[:-1]
    return [list(point) for point in hull]


def _box_preview(size_mm, xyz_mm, rpy_deg) -> dict:
    box = make_box(tuple(float(value) / 1000.0 for value in size_mm))
    matrix = transform(
        np.asarray(xyz_mm, dtype=float) / 1000.0,
        np.radians(np.asarray(rpy_deg, dtype=float)),
    )
    vertices = transform_vertices(box.vertices, matrix)
    return {
        "footprint_m": _outline_2d(vertices, (0, 1)),
        "xz_outline_m": _outline_2d(vertices, (0, 2)),
        "z_min_m": round(float(vertices[:, 2].min()), 5),
        "z_max_m": round(float(vertices[:, 2].max()), 5),
    }


def preview_geometry(compiled: CompiledWorkcell) -> dict:
    """World-frame preview geometry computed by Python, not by the page."""
    workcell = compiled.workcell
    scenario = compiled.scenario
    workpiece = workcell["workpiece"]
    seam_spec = workcell["seam"]
    workpiece_matrix = workpiece_pose_matrix(workpiece)
    rotation = workpiece_matrix[:3, :3]
    origin = workpiece_matrix[:3, 3]

    local_positions = np.asarray(scenario.seam.positions, dtype=float)
    world_positions = (rotation @ local_positions.T).T + origin
    normal_world = rotation @ np.asarray(FACES[seam_spec["face"]][0], dtype=float)
    axes_local = np.asarray(scenario.seam.torch_axis, dtype=float)
    if axes_local.ndim == 1:
        axes_local = axes_local.reshape(1, 3)
    torch_world = (rotation @ axes_local[:1].T).T[0]
    torch_world = torch_world / np.linalg.norm(torch_world)

    workpiece_box = _box_preview(
        workpiece["size_mm"], workpiece["xyz_mm"], workpiece["rpy_deg"]
    )
    fixtures = []
    for fixture in workcell["fixtures"]:
        box = _box_preview(fixture["size_mm"], fixture["xyz_mm"], fixture["rpy_deg"])
        fixtures.append(
            {
                "name": fixture["name"],
                "kind": fixture["kind"],
                "size_mm": fixture["size_mm"],
                "xyz_mm": fixture["xyz_mm"],
                "rpy_deg": fixture["rpy_deg"],
                "in_collision": fixture["in_collision"],
                "allow_tool_contact": fixture["allow_tool_contact"],
                **box,
            }
        )

    grid = scenario.grid
    candidates: list[list[float]] = []
    seen: set[tuple[float, float]] = set()
    for pose in grid.poses():
        pair = (round(float(pose[0, 3]), 5), round(float(pose[1, 3]), 5))
        if pair not in seen:
            seen.add(pair)
            candidates.append([pair[0], pair[1]])
    candidates.sort()
    length = float(np.sum(np.linalg.norm(np.diff(world_positions, axis=0), axis=1)))
    return {
        "workpiece": {
            "name": workpiece["name"],
            "size_mm": workpiece["size_mm"],
            "in_collision": workpiece["in_collision"],
            "allow_tool_contact": workpiece["allow_tool_contact"],
            **workpiece_box,
        },
        "fixtures": fixtures,
        "seam": {
            "face": seam_spec["face"],
            "face_label": FACE_LABELS[seam_spec["face"]],
            "points_mm": seam_spec["points_mm"],
            "positions_part_m": [
                [round(float(value), 6) for value in row] for row in local_positions
            ],
            "positions_world_m": [
                [round(float(value), 6) for value in row] for row in world_positions
            ],
            "surface_normal_world": [
                round(float(value), 6) for value in normal_world
            ],
            "torch_axis_world": [round(float(value), 6) for value in torch_world],
            "length_m": round(length, 5),
        },
        "workpiece_frame": {
            "origin_m": [round(float(value), 6) for value in origin],
            "axes_world": {
                "x": [round(float(value), 6) for value in rotation[:, 0]],
                "y": [round(float(value), 6) for value in rotation[:, 1]],
                "z": [round(float(value), 6) for value in rotation[:, 2]],
            },
        },
        "mounting": {
            "type": workcell["robot"]["mounting"],
            "candidates_xy_m": candidates,
            "grid_count": grid.count,
            "yaw_count": len(_axis_values(grid.yaw_deg, grid.step_yaw_deg)),
            "xs_m": [round(float(value), 6) for value in _axis_values(grid.x_m, grid.step_m)],
            "ys_m": [round(float(value), 6) for value in _axis_values(grid.y_m, grid.step_m)],
            "zs_m": [round(float(value), 6) for value in _axis_values(grid.z_m, grid.step_m)],
        },
    }


# ------------------------------------------------------------------ duplicate a premade scenario


def _symmetric_tolerance(pair, where: str) -> float:
    low, high = float(pair[0]), float(pair[1])
    if abs(low + high) > 1e-9:
        raise WorkcellError(
            f"cannot duplicate this scenario into the editor: {where} range "
            f"[{low:g}, {high:g}] is not symmetric around zero"
        )
    return max(abs(low), abs(high))


def workcell_from_scenario(scenario: Scenario, name: str | None = None) -> dict:
    """Build an editable workcell from a parsed scenario, preserving geometry.

    The new workpiece box is centred below the seam so the seam lies on its top
    face. Its world-frame seam positions, torch axes, fixtures, base grid and
    option settings are kept. Settings that the workcell editor cannot express
    (non-planar seams, asymmetric robustness ranges) are rejected with a clear
    message instead of being changed silently.
    """
    part_pose = np.asarray(scenario.part_pose, dtype=float)
    rotation = part_pose[:3, :3]
    local = np.asarray(scenario.seam.positions, dtype=float)

    if not np.allclose(local[:, 2], local[0, 2], atol=1e-7):
        raise WorkcellError(
            "cannot duplicate this scenario into the editor: its seam is not "
            "planar on one workpiece face"
        )
    if scenario.process is not None:
        normal = np.asarray(scenario.seam.surface_normal, dtype=float)
        if normal.ndim == 1:
            normal = np.broadcast_to(normal, (len(local), 3))
        if not np.allclose(normal, [0.0, 0.0, 1.0], atol=1e-7):
            raise WorkcellError(
                "cannot duplicate this scenario into the editor: the seam surface "
                "normal is not the top face normal +Z in the part frame"
            )
    else:
        axis = np.asarray(scenario.seam.torch_axis, dtype=float)
        if axis.ndim == 2:
            axis = axis[0]
        if not np.allclose(axis / np.linalg.norm(axis), [0.0, 0.0, -1.0], atol=1e-7):
            raise WorkcellError(
                "cannot duplicate this enabled scenario without a process block: "
                "its torch axis is not the top face inward normal"
            )

    span_x = float(np.ptp(local[:, 0]))
    span_y = float(np.ptp(local[:, 1]))
    size_x = max(0.10, span_x + 0.08)
    size_y = max(0.10, span_y + 0.08)
    size_z = 0.05
    size_mm = [round(size_x * 1000.0, 3), round(size_y * 1000.0, 3), round(size_z * 1000.0, 3)]
    # Put the box centre below the seam plane so seam local z becomes +size_z/2.
    centre_local = np.array(
        [float(np.mean(local[:, 0])), float(np.mean(local[:, 1])), float(local[0, 2]) - size_z / 2.0]
    )
    centre_world = part_pose[:3, :3] @ centre_local + part_pose[:3, 3]
    rpy = rpy_from_matrix(rotation)
    xyz_mm = [round(float(value) * 1000.0, 4) for value in centre_world]
    rpy_deg = [round(float(value), 6) for value in np.degrees(rpy)]
    q = local - centre_local
    points_mm = [
        [round(float(row[0]) * 1000.0, 4), round(float(row[1]) * 1000.0, 4)] for row in q
    ]

    if scenario.process is not None:
        process = scenario.process
        tangents = scenario.seam.tangents
        normals = scenario.seam.surface_normal
        axes = scenario.seam.torch_axis
        work, travel = angles_from_axes(tangents, normals, axes)
        if np.ptp(work) > 1e-5 or np.ptp(travel) > 1e-5:
            raise WorkcellError(
                "cannot duplicate this scenario into the editor: work or travel "
                "angles vary along the seam"
            )
        work_angle = float(work[0])
        travel_angle = float(travel[0])
        orientation_enabled = True
        work_tol = float(process.work_tolerance_deg)
        travel_tol = float(process.travel_tolerance_deg)
        angle_step = process.angle_step_deg
    else:
        work_angle, travel_angle = 10.0, 10.0
        orientation_enabled = False
        work_tol, travel_tol, angle_step = 3.0, 3.0, 3.0

    grid = scenario.grid
    if grid.z_m[0] < -1e-9:
        raise WorkcellError(
            "cannot duplicate this scenario into the editor: a floor mounting needs "
            "base z bounds that are zero or positive"
        )
    mounting = "floor"
    fixed_pose = {"x_mm": 0.0, "y_mm": 0.0, "z_mm": 0.0, "yaw_deg": 0.0}
    grid_count = grid.count
    if grid_count > MAX_GRID_CANDIDATES:
        raise WorkcellError(
            "cannot duplicate this scenario into the editor: its base grid has "
            f"{grid_count} candidates, above the workcell limit of {MAX_GRID_CANDIDATES}"
        )

    collision = scenario.collision
    collision_enabled = collision is not None
    fixtures = []
    if collision is not None:
        for fixture in collision.fixtures:
            fixtures.append(
                {
                    "name": fixture.name,
                    "kind": "fixture",
                    "size_mm": [round(float(value) * 1000.0, 4) for value in fixture.size_m],
                    "xyz_mm": [round(float(value) * 1000.0, 4) for value in fixture.xyz],
                    "rpy_deg": [round(math.degrees(float(value)), 6) for value in fixture.rpy_deg],
                    "in_collision": True,
                    "allow_tool_contact": bool(fixture.allow_tool_contact),
                }
            )

    def collision_setting(attr: str, default):
        return getattr(collision, attr) if collision is not None else default

    path = scenario.path
    robustness = scenario.robustness
    validation = scenario.validation
    robust_base_xyz = [2.0, 2.0, 0.0]
    robust_base_rpy = [0.0, 0.0, 1.0]
    robust_part_xyz = [1.0, 1.0, 0.0]
    robust_part_rpy = [0.0, 0.0, 0.0]
    if robustness is not None:
        robust_base_xyz = [
            round(_symmetric_tolerance(pair, f"robustness.base.xyz_m[{index}]") * 1000.0, 4)
            for index, pair in enumerate(robustness.base.xyz_m)
        ]
        robust_base_rpy = [
            round(_symmetric_tolerance(pair, f"robustness.base.rpy_deg[{index}]"), 6)
            for index, pair in enumerate(robustness.base.rpy_deg)
        ]
        robust_part_xyz = [
            round(_symmetric_tolerance(pair, f"robustness.part.xyz_m[{index}]") * 1000.0, 4)
            for index, pair in enumerate(robustness.part.xyz_m)
        ]
        robust_part_rpy = [
            round(_symmetric_tolerance(pair, f"robustness.part.rpy_deg[{index}]"), 6)
            for index, pair in enumerate(robustness.part.rpy_deg)
        ]

    source = {
        "schema_version": SCHEMA_VERSION,
        "name": name or scenario.name,
        "robot": {
            "model": scenario.robot,
            "mounting": mounting,
            "search": {
                "x_mm": [round(float(value) * 1000.0, 4) for value in grid.x_m],
                "y_mm": [round(float(value) * 1000.0, 4) for value in grid.y_m],
                "z_mm": [round(float(value) * 1000.0, 4) for value in grid.z_m],
                "yaw_deg": [round(float(value), 6) for value in grid.yaw_deg],
                "step_mm": round(float(grid.step_m) * 1000.0, 4),
                "step_yaw_deg": round(float(grid.step_yaw_deg), 6),
            },
            "fixed_pose": fixed_pose,
            "tcp_offset_mm": [
                round(float(value) * 1000.0, 4) for value in scenario.tcp_offset[:3, 3]
            ],
        },
        "workpiece": {
            "name": "workpiece",
            "size_mm": size_mm,
            "xyz_mm": xyz_mm,
            "rpy_deg": rpy_deg,
            # Preserve the original collision behaviour: the premade scenario
            # did not add the part as a collision obstacle.
            "in_collision": False,
            "allow_tool_contact": True,
        },
        "fixtures": fixtures,
        "seam": {
            "mode": "straight" if len(points_mm) == 2 else "multi",
            "face": "top",
            "points_mm": points_mm,
            "orientation_enabled": orientation_enabled,
            "work_angle_deg": round(work_angle, 6),
            "travel_angle_deg": round(travel_angle, 6),
            "work_tolerance_deg": work_tol,
            "travel_tolerance_deg": travel_tol,
            "angle_step_deg": angle_step,
            "spin_samples": scenario.seam.spin_samples,
        },
        "collision": {
            "enabled": collision_enabled,
            "self_collision": bool(collision_setting("self_collision", True)),
            "resolution_rad": float(collision_setting("resolution_rad", 0.05)),
            "adaptive": bool(collision_setting("adaptive", True)),
            "min_resolution_rad": float(collision_setting("min_resolution_rad", 0.01)),
            "max_samples": int(collision_setting("max_samples", 20)),
            "max_refinements": int(collision_setting("max_refinements", 4)),
            "clearance_threshold_mm": round(
                float(collision_setting("clearance_threshold_m", 0.02)) * 1000.0, 4
            ),
        },
        "evaluation": {
            "joint_limit_margin": float(scenario.criteria.joint_limit_margin),
            "restarts": int(scenario.restarts),
            "seed": int(scenario.seed),
            "path_enabled": path is not None,
            "max_joint_jump_deg": float(path.max_joint_jump_deg) if path is not None else 40.0,
            "seeds_per_layer": int(path.seeds_per_layer) if path is not None else 2,
            "robustness_enabled": robustness is not None,
            "robustness_trials": int(robustness.trials) if robustness is not None else 20,
            "robustness_seed": int(robustness.seed) if robustness is not None else int(scenario.seed),
            "robustness_required_success_rate": (
                float(robustness.required_success_rate) if robustness is not None else 0.95
            ),
            "robustness_max_placements": (
                int(robustness.max_placements) if robustness is not None else 1
            ),
            "robustness_collision": bool(
                robustness is not None and robustness.collision and collision_enabled
            ),
            "robustness_base_xyz_mm": robust_base_xyz,
            "robustness_base_rpy_deg": robust_base_rpy,
            "robustness_part_xyz_mm": robust_part_xyz,
            "robustness_part_rpy_deg": robust_part_rpy,
            "dense_enabled": validation is not None,
            "dense_factor": int(validation.dense_factor) if validation is not None else 2,
            "dense_max_placements": (
                int(validation.max_placements) if validation is not None else 1
            ),
            "max_tool_deviation_mm": (
                None
                if validation is None or validation.max_tool_deviation_m is None
                else round(float(validation.max_tool_deviation_m) * 1000.0, 4)
            ),
        },
    }
    try:
        return normalize_workcell(source)
    except WorkcellError:
        raise
