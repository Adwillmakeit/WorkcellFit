"""Per-waypoint feasibility of a base placement.

A waypoint passes when at least one sampled torch frame at that waypoint has an
inverse-kinematics solution whose joints sit inside the shrunk limits. A
placement is feasible when the fraction of passing waypoints reaches the
configured rate -- 100% by default (plan 16.3).

Collision is checked when a checker is supplied. Each solved waypoint is
checked, and the move from the previous waypoint is sampled too, so a clear
waypoint can fail on the segment before it (PROJECT.md 16.4). Path continuity
is the `pathik` stage, which has its own collision check. A reported failure
therefore means "no solution was found among the sampled frames and
restarts", which is the conservative direction: it can miss a placement,
never invent one. Metrics are computed only from solutions actually found,
and manipulability is reported without ever gating feasibility.
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from workcellfit.kinematics.fk import forward_kinematics
from workcellfit.kinematics.ik import inverse_kinematics
from workcellfit.kinematics.jacobian import jacobian_from_state
from workcellfit.kinematics.manipulability import yoshikawa
from typing import TYPE_CHECKING

from workcellfit.robots.model import RobotModel
from workcellfit.tasks.seam import Seam
from workcellfit.transform import invert

if TYPE_CHECKING:
    from workcellfit.collision.scene import CollisionChecker, PathCheckSettings

UNREACHABLE = "unreachable"
JOINT_LIMIT = "joint_limit"
DISCONTINUOUS = "discontinuous"
ORIENTATION = "orientation"


@dataclass(frozen=True)
class PlacementCriteria:
    """The plan's feasibility defaults, as scenario settings."""

    required_waypoint_pass_rate: float = 1.0
    joint_limit_margin: float = 0.05

    def __post_init__(self) -> None:
        if not 0.0 <= self.required_waypoint_pass_rate <= 1.0:
            raise ValueError("required_waypoint_pass_rate must be in [0, 1]")
        if not 0.0 <= self.joint_limit_margin < 0.5:
            raise ValueError("joint_limit_margin must be in [0, 0.5)")


@dataclass(frozen=True)
class WaypointFailure:
    """Why one waypoint could not be reached."""

    index: int
    reason: str


@dataclass(frozen=True, eq=False)
class PlacementResult:
    """Outcome of checking one base pose against a seam.

    ``solutions`` holds one configuration per waypoint, or ``None`` where the
    waypoint failed or was not evaluated (with ``stop_at_first_failure``).
    The three metrics describe the whole seam at the tool (so they include
    ``tcp_offset``), and are left as ``None`` whenever the check stopped early
    or any waypoint failed. For the same reason ``pass_rate`` is a lower bound
    when the scan stopped at the first failure: the remaining waypoints were
    never tried.
    """

    base_pose: np.ndarray
    pass_rate: float
    failures: tuple[WaypointFailure, ...]
    solutions: tuple[np.ndarray | None, ...]
    reach_margin: float | None
    joint_margin: float | None
    min_manipulability: float | None
    required_pass_rate: float = 1.0
    collision_checked: bool = False
    collisions: tuple[str, ...] = ()
    collision_settings: "PathCheckSettings | None" = None
    collision_samples: int = 0
    collision_refined_samples: int = 0
    min_clearance: float | None = None
    closest_pair: str | None = None

    @property
    def feasible(self) -> bool:
        if self.collision_checked and self.collisions:
            return False
        if self.failures:
            return False
        return self.pass_rate >= self.required_pass_rate - 1e-12


@lru_cache(maxsize=None)
def max_reach(model: RobotModel) -> float:
    """Largest tool distance from the base origin the model can produce.

    Sampled rather than derived: a closed-form maximum only exists for special
    geometries, and this value is used solely to normalise the reach metric.
    The sample is seeded, so repeated calls agree. It uses the model's own
    tool offset, so a per-query ``tcp_offset`` is not reflected here.
    """
    lower, upper = model.q_bounds(0.0)
    low = np.where(np.isfinite(lower), lower, -np.pi)
    high = np.where(np.isfinite(upper), upper, np.pi)
    rng = np.random.default_rng(0)
    best = float(np.linalg.norm(forward_kinematics(model, model.clip((low + high) / 2)).position))
    for _ in range(2048):
        radius = float(np.linalg.norm(forward_kinematics(model, rng.uniform(low, high)).position))
        best = max(best, radius)
    return best


def joint_margin(model: RobotModel, q: np.ndarray) -> float:
    """Smallest distance to a joint limit as a fraction of that joint's range."""
    smallest = np.inf
    for value, joint in zip(q, model.movable_joints):
        if joint.lower is None or joint.upper is None:
            continue
        span = joint.upper - joint.lower
        if span <= 0.0:
            continue
        distance = min(value - joint.lower, joint.upper - value) / span
        smallest = min(smallest, float(distance))
    return float(smallest)


def evaluate_targets(
    model: RobotModel,
    targets: np.ndarray,
    base_pose: np.ndarray,
    *,
    criteria: PlacementCriteria = PlacementCriteria(),
    tcp_offset: np.ndarray | None = None,
    restarts: int = 3,
    rng: np.random.Generator | None = None,
    stop_at_first_failure: bool = True,
    collision_checker: "CollisionChecker | None" = None,
    collision_settings: "PathCheckSettings | None" = None,
    tool_validator=None,
) -> PlacementResult:
    """Check one base pose against precomputed world-frame targets.

    ``targets`` is ``(waypoints, samples, 4, 4)`` as returned by
    :meth:`Seam.frames`. Each waypoint succeeds on its first frame with an IK
    solution inside the limit margin; the next waypoint is seeded from that
    solution, which both speeds the search and favours continuity.

    With a collision checker, the move between two solved waypoints is
    sampled too. A clear waypoint can still fail because the arm hits
    something between it and the previous waypoint.
    """
    targets = np.asarray(targets, dtype=float)
    if targets.ndim != 4 or targets.shape[2:] != (4, 4):
        raise ValueError("targets must be (waypoints, samples, 4, 4)")
    base_pose = np.asarray(base_pose, dtype=float)
    if base_pose.shape != (4, 4):
        raise ValueError("base_pose must be a 4x4 transform")
    if targets.shape[0] == 0:
        raise ValueError("targets must contain at least one waypoint")

    rng = np.random.default_rng(0) if rng is None else rng
    into_base = invert(base_pose)
    margin = criteria.joint_limit_margin

    collision_checked = collision_checker is not None
    collisions_all: list[str] = []
    collision_samples = 0
    collision_refined = 0
    min_clearance: float | None = None
    closest_pair: str | None = None

    solutions: list[np.ndarray | None] = [None] * len(targets)
    failures: list[WaypointFailure] = []
    passed = 0
    seed = None
    previous_q: np.ndarray | None = None

    for index, frames in enumerate(targets):
        reason = UNREACHABLE
        found = None
        for target in frames:
            result = inverse_kinematics(
                model,
                into_base @ target,
                seed=seed,
                tcp_offset=tcp_offset,
                margin_fraction=0.0,
                restarts=restarts,
                rng=rng,
            )
            if result.success and model.within_limits(result.q, margin):
                found = result.q
                break
            if result.success:
                reason = JOINT_LIMIT
        if found is None:
            if tool_validator is not None and reason == UNREACHABLE:
                # Only process-valid tool axes were offered at this waypoint.
                reason = ORIENTATION
            failures.append(WaypointFailure(index, reason))
            if stop_at_first_failure:
                break
            continue
        if tool_validator is not None:
            state = forward_kinematics(model, found, tcp_offset)
            tool_poses = (base_pose @ state.tcp)[None, :, :]
            if tool_validator(tool_poses, indices=[index]):
                failures.append(WaypointFailure(index, ORIENTATION))
                if stop_at_first_failure:
                    break
                continue
        if collision_checker is not None:
            if np.allclose(base_pose, np.eye(4), atol=1e-12):
                state_collisions = collision_checker.check_q(found, tcp_offset)
            else:
                state_collisions = collision_checker.check_q(
                    found, tcp_offset, base_pose=base_pose
                )
            if state_collisions:
                collisions_all.extend(state_collisions)
                failures.append(WaypointFailure(index, "collision"))
                if stop_at_first_failure:
                    break
                continue
            if previous_q is not None:
                # The move from the previous waypoint is part of the path, so
                # a collision in the middle of it fails this placement.
                report_kwargs = {}
                if not np.allclose(base_pose, np.eye(4), atol=1e-12):
                    report_kwargs["base_pose"] = base_pose
                report = collision_checker.check_path_report(
                    [
                        forward_kinematics(model, previous_q, tcp_offset),
                        forward_kinematics(model, found, tcp_offset),
                    ],
                    q_path=[previous_q, found],
                    tcp_offset=tcp_offset,
                    settings=collision_settings,
                    segment_offset=max(0, index - 1),
                    **report_kwargs,
                )
                collision_samples += report.samples_checked
                collision_refined += report.refined_samples
                if report.min_clearance is not None and (
                    min_clearance is None or report.min_clearance < min_clearance
                ):
                    min_clearance = report.min_clearance
                    closest_pair = report.closest_pair
                if report.collisions:
                    collisions_all.extend(report.labels)
                    failures.append(WaypointFailure(index, "collision"))
                    if stop_at_first_failure:
                        break
                    continue
        solutions[index] = found
        seed = found
        previous_q = found
        passed += 1

    reach = max_reach(model)
    complete = not failures
    if complete:
        # Metrics belong to the tool, so they use the query's TCP offset.
        # max_reach stays on the model's own tool (see its docstring).
        states = [
            forward_kinematics(model, q, tcp_offset) for q in solutions if q is not None
        ]
        radii = [float(np.linalg.norm(state.position)) for state in states]
        reach_margin = min(radius / reach for radius in radii) if reach > 0.0 else None
        limit_margin = min(joint_margin(model, q) for q in solutions if q is not None)
        manipulability = min(
            yoshikawa(jacobian_from_state(model, state)) for state in states
        )
    else:
        reach_margin = limit_margin = manipulability = None

    return PlacementResult(
        base_pose=base_pose,
        pass_rate=passed / len(targets),
        failures=tuple(failures),
        solutions=tuple(solutions),
        reach_margin=reach_margin,
        joint_margin=limit_margin,
        min_manipulability=manipulability,
        required_pass_rate=criteria.required_waypoint_pass_rate,
        collision_checked=collision_checked,
        collisions=tuple(dict.fromkeys(collisions_all)),
        collision_settings=collision_settings,
        collision_samples=collision_samples,
        collision_refined_samples=collision_refined,
        min_clearance=min_clearance,
        closest_pair=closest_pair,
    )


def evaluate_placement(
    model: RobotModel,
    seam: Seam,
    base_pose: np.ndarray,
    *,
    part_pose: np.ndarray | None = None,
    criteria: PlacementCriteria = PlacementCriteria(),
    tcp_offset: np.ndarray | None = None,
    restarts: int = 3,
    rng: np.random.Generator | None = None,
    stop_at_first_failure: bool = True,
    collision_checker=None,
    collision_settings=None,
) -> PlacementResult:
    """Check one base pose against a seam placed by ``part_pose``."""
    return evaluate_targets(
        model,
        seam.frames(part_pose),
        base_pose,
        criteria=criteria,
        tcp_offset=tcp_offset,
        restarts=restarts,
        rng=rng,
        stop_at_first_failure=stop_at_first_failure,
        collision_checker=collision_checker,
        collision_settings=collision_settings,
        tool_validator=seam.tool_frame_validator(part_pose),
    )
