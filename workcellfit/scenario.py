"""YAML scenario file: one file describes one search (plan 5.4).

The file holds only what the engine can act on today: a seam in the part
frame, a base grid, and the feasibility settings. Unknown keys are an error,
not silently ignored, so a typo cannot change a result without a warning.
Units are metres and degrees, as in the plan.

A scenario can enable collision with box fixtures and path-sampling settings,
and can add robustness trials, a dense validation check and a process block.
The only process implemented today is welding orientation constraints. Unknown
keys and unsupported process types are errors, not silently ignored.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from workcellfit.placement import BaseGrid, PlacementCriteria
from workcellfit.processes import ProcessConstraint, WeldingConstraint
from workcellfit.robustness import PerturbationRanges, RobustnessSettings
from workcellfit.tasks import Seam
from workcellfit.transform import transform
from workcellfit.validation import ValidationSettings

TOP_LEVEL = (
    "name",
    "robot",
    "tool",
    "part",
    "seam",
    "search",
    "criteria",
    "path",
    "robustness",
    "validation",
    "run",
    "collision",
    "process",
)
NAME_CHARS = set("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._-")


class ScenarioError(ValueError):
    """The scenario file is missing a key, has an unknown key, or bad values."""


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
        raise ScenarioError(f"{where} must be a mapping")
    unknown = sorted(set(value) - set(required) - set(optional))
    if unknown:
        raise ScenarioError(f"{where}: unknown key(s) {', '.join(unknown)}")
    missing = [key for key in required if key not in value]
    if missing:
        raise ScenarioError(f"{where}: missing key(s) {', '.join(missing)}")
    return value


def _number(value: Any, where: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ScenarioError(f"{where} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ScenarioError(f"{where} must be finite")
    return number


def _integer(value: Any, where: str, low: int, high: int) -> int:
    number = _number(value, where)
    if number != int(number):
        raise ScenarioError(f"{where} must be a whole number")
    number = int(number)
    if not low <= number <= high:
        raise ScenarioError(f"{where} must be between {low} and {high}")
    return number


def _vector(value: Any, where: str, size: int = 3) -> np.ndarray:
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise ScenarioError(f"{where} must be a list of {size} numbers")
    return np.array([_number(item, f"{where}[{index}]") for index, item in enumerate(value)])


def _pair(value: Any, where: str) -> tuple[float, float]:
    low, high = _vector(value, where, 2)
    if low > high:
        raise ScenarioError(f"{where} lower bound exceeds upper bound")
    return (float(low), float(high))


def _three_pairs(value: Any, where: str) -> tuple[tuple[float, float], ...]:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ScenarioError(f"{where} must be a list of 3 [low, high] pairs")
    return tuple(_pair(item, f"{where}[{index}]") for index, item in enumerate(value))


def _axis_set(value: Any, where: str, count: int) -> np.ndarray:
    """One vector of length 3, or one vector per seam waypoint."""
    def is_number(item: Any) -> bool:
        return not isinstance(item, bool) and isinstance(item, (int, float))

    if not isinstance(value, (list, tuple)):
        raise ScenarioError(f"{where} must be a vector or a list of vectors")
    if len(value) == 3 and all(is_number(item) for item in value):
        return _vector(value, where)
    if len(value) == count and all(isinstance(item, (list, tuple)) for item in value):
        return np.array(
            [_vector(item, f"{where}[{index}]") for index, item in enumerate(value)]
        )
    raise ScenarioError(
        f"{where} must be one 3-number vector or {count} 3-number vectors"
    )


def _resample(points: np.ndarray, spacing: float) -> np.ndarray:
    """Points along the polyline, about ``spacing`` metres apart."""
    if spacing <= 0.0:
        raise ScenarioError("seam.spacing_m must be positive")
    lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
    cumulative = np.concatenate(([0.0], np.cumsum(lengths)))
    total = float(cumulative[-1])
    if total <= 0.0:
        raise ScenarioError("seam.waypoints_m must not all be the same point")
    count = max(2, int(math.ceil(total / spacing)) + 1)
    distances = np.linspace(0.0, total, count)
    return np.column_stack(
        [np.interp(distances, cumulative, points[:, axis]) for axis in range(3)]
    )


@dataclass(frozen=True)
class PathSettings:
    """Settings for the path-continuous check (plan 6.3).

    The path check always needs every waypoint, so it pairs only with
    ``criteria.required_waypoint_pass_rate: 1.0``; the loader rejects any
    other value in path mode.
    """

    max_joint_jump_deg: float = 40.0
    seeds_per_layer: int = 2

    def __post_init__(self) -> None:
        if not 0.0 < self.max_joint_jump_deg <= 180.0:
            raise ValueError("path.max_joint_jump_deg must be in (0, 180]")
        if not 0 <= self.seeds_per_layer <= 6:
            raise ValueError("path.seeds_per_layer must be between 0 and 6")


@dataclass(frozen=True)
class CollisionFixture:
    """One box-shaped obstacle for collision checking (simplified geometry)."""

    name: str
    size_m: tuple[float, float, float]
    xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rpy_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)
    allow_tool_contact: bool = False


@dataclass(frozen=True)
class CollisionSettings:
    """Collision-checking settings for one scenario.

    The sampling values are those of
    :class:`workcellfit.collision.scene.PathCheckSettings`. They are repeated
    here so the loader does not import the collision package.
    """

    self_collision: bool = True
    fixtures: tuple[CollisionFixture, ...] = ()
    resolution_rad: float = 0.10
    adaptive: bool = True
    min_resolution_rad: float = 0.01
    max_samples: int = 20
    max_refinements: int = 4
    clearance_threshold_m: float = 0.02

    def __post_init__(self) -> None:
        if not 0.0 < self.resolution_rad <= math.pi:
            raise ValueError("collision.resolution_rad must be in (0, pi]")
        if not 0.0 < self.min_resolution_rad <= self.resolution_rad:
            raise ValueError(
                "collision.min_resolution_rad must be in (0, resolution_rad]"
            )
        if not 1 <= self.max_samples <= 200:
            raise ValueError("collision.max_samples must be between 1 and 200")
        if not 0 <= self.max_refinements <= 8:
            raise ValueError("collision.max_refinements must be between 0 and 8")
        if not 0.0 <= self.clearance_threshold_m <= 1.0:
            raise ValueError("collision.clearance_threshold_m must be in [0, 1]")


@dataclass(frozen=True)
class Scenario:
    """One search, ready to run."""

    name: str
    robot: str
    seam: Seam
    grid: BaseGrid
    criteria: PlacementCriteria
    part_pose: np.ndarray
    tcp_offset: np.ndarray
    seed: int = 0
    restarts: int = 3
    path: PathSettings | None = None
    robustness: RobustnessSettings | None = None
    validation: ValidationSettings | None = None
    collision: CollisionSettings | None = None
    process: ProcessConstraint | None = None


def parse_scenario(document: Any) -> Scenario:
    """Build a :class:`Scenario` from a loaded YAML mapping."""
    if not isinstance(document, dict):
        raise ScenarioError("scenario must be a mapping at the top level")
    return _build(document)


def _build(scenario: dict) -> Scenario:
    unknown = sorted(set(scenario) - set(TOP_LEVEL))
    if unknown:
        raise ScenarioError(f"scenario: unknown key(s) {', '.join(unknown)}")

    name = scenario.get("name", "scenario")
    if not isinstance(name, str) or not name:
        raise ScenarioError("name must be a non-empty string")
    if set(name) - NAME_CHARS:
        raise ScenarioError("name may only use letters, digits, '.', '_' and '-'")

    robot = scenario.get("robot", "ur10e")
    if not isinstance(robot, str) or not robot:
        raise ScenarioError("robot must be a non-empty string")

    tool = _mapping(scenario.get("tool"), "tool", optional=("tcp_offset_m",))
    # A translation only; the engine wants a 4x4 tool transform.
    tcp_offset = transform(
        _vector(tool.get("tcp_offset_m", [0.0, 0.0, 0.0]), "tool.tcp_offset_m")
    )

    part = _mapping(scenario.get("part"), "part", optional=("pose",))
    pose = _mapping(part.get("pose"), "part.pose", optional=("xyz", "rpy_deg"))
    part_pose = transform(
        _vector(pose.get("xyz", [0.0, 0.0, 0.0]), "part.pose.xyz"),
        np.radians(_vector(pose.get("rpy_deg", [0.0, 0.0, 0.0]), "part.pose.rpy_deg")),
    )

    seam = _mapping(
        scenario.get("seam"),
        "seam",
        required=("waypoints_m",),
        optional=("torch_axis", "spin_samples", "spacing_m"),
    )
    raw = seam["waypoints_m"]
    if not isinstance(raw, (list, tuple)) or len(raw) < 2:
        raise ScenarioError("seam.waypoints_m must list at least two points")
    points = np.array([_vector(item, f"seam.waypoints_m[{index}]") for index, item in enumerate(raw)])
    if "spacing_m" in seam:
        points = _resample(points, _number(seam["spacing_m"], "seam.spacing_m"))
    has_torch_axis = "torch_axis" in seam
    torch_axis = (
        _axis_set(seam["torch_axis"], "seam.torch_axis", len(points))
        if has_torch_axis
        else None
    )
    spin_samples = _integer(seam.get("spin_samples", 12), "seam.spin_samples", 1, 72)

    process = None
    surface_normal = None
    if "process" in scenario:
        process, surface_normal = _process_settings(
            scenario["process"], len(points), has_torch_axis=has_torch_axis
        )
    elif torch_axis is None:
        # Legacy scenarios without a process keep the fixed down-facing torch.
        torch_axis = _vector([0.0, 0.0, -1.0], "seam.torch_axis")

    search = _mapping(
        scenario.get("search"),
        "search",
        required=("x_m", "y_m", "z_m", "yaw_deg"),
        optional=("step_m", "step_yaw_deg"),
    )
    grid = BaseGrid(
        x_m=_pair(search["x_m"], "search.x_m"),
        y_m=_pair(search["y_m"], "search.y_m"),
        z_m=_pair(search["z_m"], "search.z_m"),
        yaw_deg=_pair(search["yaw_deg"], "search.yaw_deg"),
        step_m=_number(search.get("step_m", 0.05), "search.step_m"),
        step_yaw_deg=_number(search.get("step_yaw_deg", 15.0), "search.step_yaw_deg"),
    )

    criteria_spec = _mapping(
        scenario.get("criteria"),
        "criteria",
        optional=("required_waypoint_pass_rate", "joint_limit_margin"),
    )
    criteria = PlacementCriteria(
        required_waypoint_pass_rate=_number(
            criteria_spec.get("required_waypoint_pass_rate", 1.0),
            "criteria.required_waypoint_pass_rate",
        ),
        joint_limit_margin=_number(
            criteria_spec.get("joint_limit_margin", 0.05), "criteria.joint_limit_margin"
        ),
    )

    path = None
    if "path" in scenario:
        path = _path_settings(scenario["path"])
        # A path through every waypoint cannot accept a partial pass rate.
        if criteria.required_waypoint_pass_rate < 1.0 - 1e-12:
            raise ScenarioError(
                "criteria.required_waypoint_pass_rate must be 1.0 when a path "
                "block is present: a continuous path must connect every waypoint"
            )

    run = _mapping(scenario.get("run"), "run", optional=("seed", "restarts"))
    seed = _integer(run.get("seed", 0), "run.seed", 0, 2**32 - 1)
    restarts = _integer(run.get("restarts", 3), "run.restarts", 1, 12)

    collision = None
    if "collision" in scenario:
        collision = _collision_settings(scenario["collision"])

    robustness = None
    if "robustness" in scenario:
        # Robustness re-checks the path, so the path stage must be active.
        if path is None:
            raise ScenarioError(
                "a robustness block needs a path block: robustness re-checks "
                "path-continuous feasibility"
            )
        robustness = _robustness_settings(
            scenario["robustness"], seed, has_collision=collision is not None
        )

    validation = None
    if "validation" in scenario:
        # The dense check re-runs the path check, so the path stage must be on.
        if path is None:
            raise ScenarioError(
                "a validation block needs a path block: the dense check "
                "re-runs the path-continuous check"
            )
        validation = _validation_settings(scenario["validation"])

    try:
        seam_model = Seam(
            positions=points,
            torch_axis=torch_axis,
            spin_samples=spin_samples,
            surface_normal=surface_normal,
            process=process,
        )
    except ValueError as exc:
        raise ScenarioError(str(exc)) from None

    return Scenario(
        name=name,
        robot=robot,
        seam=seam_model,
        grid=grid,
        criteria=criteria,
        part_pose=part_pose,
        tcp_offset=tcp_offset,
        seed=seed,
        restarts=restarts,
        path=path,
        robustness=robustness,
        validation=validation,
        collision=collision,
        process=process,
    )


def _process_settings(
    value: Any, waypoints: int, *, has_torch_axis: bool
) -> tuple[WeldingConstraint, np.ndarray]:
    spec = _mapping(
        value,
        "process",
        required=("type", "surface_normal"),
        optional=(
            "work_angle_deg",
            "travel_angle_deg",
            "work_angle_tolerance_deg",
            "travel_angle_tolerance_deg",
            "angle_step_deg",
        ),
    )
    if spec["type"] != "welding":
        raise ScenarioError(
            f"process.type: unsupported process {spec['type']!r}; only 'welding' is implemented"
        )
    surface_normal = _axis_set(spec["surface_normal"], "process.surface_normal", waypoints)
    has_angles = "work_angle_deg" in spec or "travel_angle_deg" in spec
    if not has_torch_axis and not has_angles:
        raise ScenarioError(
            "process: give seam.torch_axis or process.work_angle_deg and "
            "process.travel_angle_deg"
        )
    if has_torch_axis and has_angles:
        raise ScenarioError(
            "process: give either seam.torch_axis or process.work_angle_deg and "
            "process.travel_angle_deg, not both"
        )
    if has_angles and ("work_angle_deg" not in spec or "travel_angle_deg" not in spec):
        raise ScenarioError(
            "process: work_angle_deg and travel_angle_deg must be given together"
        )
    step = spec.get("angle_step_deg")
    try:
        constraint = WeldingConstraint(
            work_angle_deg=(
                None
                if "work_angle_deg" not in spec
                else _number(spec["work_angle_deg"], "process.work_angle_deg")
            ),
            travel_angle_deg=(
                None
                if "travel_angle_deg" not in spec
                else _number(spec["travel_angle_deg"], "process.travel_angle_deg")
            ),
            work_tolerance_deg=_number(
                spec.get("work_angle_tolerance_deg", 0.0),
                "process.work_angle_tolerance_deg",
            ),
            travel_tolerance_deg=_number(
                spec.get("travel_angle_tolerance_deg", 0.0),
                "process.travel_angle_tolerance_deg",
            ),
            angle_step_deg=(
                None
                if step is None
                else _number(step, "process.angle_step_deg")
            ),
        )
    except ValueError as exc:
        raise ScenarioError(str(exc)) from None
    return constraint, surface_normal


def _path_settings(value: Any) -> PathSettings:
    spec = _mapping(value, "path", optional=("max_joint_jump_deg", "seeds_per_layer"))
    try:
        return PathSettings(
            max_joint_jump_deg=_number(
                spec.get("max_joint_jump_deg", 40.0), "path.max_joint_jump_deg"
            ),
            seeds_per_layer=_integer(
                spec.get("seeds_per_layer", 2), "path.seeds_per_layer", 0, 6
            ),
        )
    except ValueError as exc:
        raise ScenarioError(str(exc)) from None


def _robustness_settings(
    value: Any, default_seed: int, *, has_collision: bool = False
) -> RobustnessSettings:
    spec = _mapping(
        value,
        "robustness",
        optional=(
            "trials",
            "seed",
            "required_success_rate",
            "max_placements",
            "base",
            "part",
            "collision",
        ),
    )
    if "collision" in spec:
        use_collision = spec["collision"]
        if not isinstance(use_collision, bool):
            raise ScenarioError("robustness.collision must be true or false")
        if use_collision and not has_collision:
            raise ScenarioError(
                "robustness.collision is true but the scenario has no collision block"
            )
    else:
        # Collision runs when the scenario defines a collision block.
        use_collision = has_collision
    try:
        return RobustnessSettings(
            trials=_integer(spec.get("trials", 50), "robustness.trials", 1, 10000),
            seed=_integer(
                spec.get("seed", default_seed), "robustness.seed", 0, 2**32 - 1
            ),
            required_success_rate=_number(
                spec.get("required_success_rate", 0.95),
                "robustness.required_success_rate",
            ),
            max_placements=_integer(
                spec.get("max_placements", 1), "robustness.max_placements", 1, 100
            ),
            base=_perturbation(spec.get("base"), "robustness.base"),
            part=_perturbation(spec.get("part"), "robustness.part"),
            collision=use_collision,
        )
    except ValueError as exc:
        raise ScenarioError(str(exc)) from None


def _perturbation(value: Any, where: str) -> PerturbationRanges:
    spec = _mapping(value, where, optional=("xyz_m", "rpy_deg"))
    try:
        return PerturbationRanges(
            xyz_m=_three_pairs(spec.get("xyz_m", [[0.0, 0.0]] * 3), f"{where}.xyz_m"),
            rpy_deg=_three_pairs(spec.get("rpy_deg", [[0.0, 0.0]] * 3), f"{where}.rpy_deg"),
        )
    except ValueError as exc:
        raise ScenarioError(str(exc)) from None


def _validation_settings(value: Any) -> ValidationSettings:
    spec = _mapping(
        value,
        "validation",
        optional=("dense_factor", "max_placements", "max_tool_deviation_m"),
    )
    deviation = spec.get("max_tool_deviation_m")
    try:
        return ValidationSettings(
            dense_factor=_integer(
                spec.get("dense_factor", 2), "validation.dense_factor", 2, 20
            ),
            max_placements=_integer(
                spec.get("max_placements", 3), "validation.max_placements", 1, 100
            ),
            max_tool_deviation_m=(
                None
                if deviation is None
                else _number(deviation, "validation.max_tool_deviation_m")
            ),
        )
    except ValueError as exc:
        raise ScenarioError(str(exc)) from None


def _collision_settings(value: Any) -> CollisionSettings:
    spec = _mapping(
        value,
        "collision",
        optional=(
            "self_collision",
            "fixtures",
            "resolution_rad",
            "adaptive",
            "min_resolution_rad",
            "max_samples",
            "max_refinements",
            "clearance_threshold_m",
        ),
    )
    self_collision = True
    if "self_collision" in spec:
        if not isinstance(spec["self_collision"], bool):
            raise ScenarioError("collision.self_collision must be true or false")
        self_collision = bool(spec["self_collision"])
    fixtures: list[CollisionFixture] = []
    if "fixtures" in spec:
        raw = spec["fixtures"]
        if not isinstance(raw, (list, tuple)):
            raise ScenarioError("collision.fixtures must be a list")
        for index, item in enumerate(raw):
            where = f"collision.fixtures[{index}]"
            f_spec = _mapping(
                item,
                where,
                required=("name", "size_m"),
                optional=("xyz", "rpy_deg", "allow_tool_contact"),
            )
            name = f_spec["name"]
            if not isinstance(name, str) or not name:
                raise ScenarioError(f"{where}.name must be a non-empty string")
            size = _vector(f_spec["size_m"], f"{where}.size_m")
            if np.any(size <= 0):
                raise ScenarioError(f"{where}.size_m must be positive")
            xyz = _vector(f_spec.get("xyz", [0.0, 0.0, 0.0]), f"{where}.xyz")
            rpy = np.radians(
                _vector(f_spec.get("rpy_deg", [0.0, 0.0, 0.0]), f"{where}.rpy_deg")
            )
            allow = f_spec.get("allow_tool_contact", False)
            if not isinstance(allow, bool):
                raise ScenarioError(f"{where}.allow_tool_contact must be true or false")
            fixtures.append(
                CollisionFixture(
                    name=name,
                    size_m=(float(size[0]), float(size[1]), float(size[2])),
                    xyz=(float(xyz[0]), float(xyz[1]), float(xyz[2])),
                    rpy_deg=(float(rpy[0]), float(rpy[1]), float(rpy[2])),
                    allow_tool_contact=bool(allow),
                )
            )
    adaptive = spec.get("adaptive", True)
    if not isinstance(adaptive, bool):
        raise ScenarioError("collision.adaptive must be true or false")
    try:
        return CollisionSettings(
            self_collision=self_collision,
            fixtures=tuple(fixtures),
            resolution_rad=_number(
                spec.get("resolution_rad", 0.10), "collision.resolution_rad"
            ),
            adaptive=adaptive,
            min_resolution_rad=_number(
                spec.get("min_resolution_rad", 0.01),
                "collision.min_resolution_rad",
            ),
            max_samples=_integer(
                spec.get("max_samples", 20), "collision.max_samples", 1, 200
            ),
            max_refinements=_integer(
                spec.get("max_refinements", 4),
                "collision.max_refinements",
                0,
                8,
            ),
            clearance_threshold_m=_number(
                spec.get("clearance_threshold_m", 0.02),
                "collision.clearance_threshold_m",
            ),
        )
    except ValueError as exc:
        raise ScenarioError(str(exc)) from None


def load_scenario(path: str | Path) -> Scenario:
    """Read a YAML scenario file."""
    path = Path(path)
    try:
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
    except OSError as exc:
        raise ScenarioError(f"cannot read {path}: {exc}") from None
    except yaml.YAMLError as exc:
        raise ScenarioError(f"{path} is not valid YAML: {exc}") from None
    if document is None:
        raise ScenarioError(f"{path} is empty")
    if not isinstance(document, dict):
        raise ScenarioError(f"{path} must contain a mapping at the top level")
    return _build(document)
