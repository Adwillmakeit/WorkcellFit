"""Path-continuous IK: a layered graph and dynamic programming (plan 6.3).

Per-point reachability is not enough. A placement can reach every waypoint
individually and still be useless, because the arm would have to flip a joint
between two waypoints. This module solves that:

1. For each waypoint, collect the inverse-kinematics solutions of every spin
   sample. Seeds come from the previous layer first, so the solver tends to
   return the branch that continues the previous pose.
2. Join solutions on neighbouring waypoints when the largest joint change is
   within ``max_joint_jump``. The edge cost is the joint-space distance.
3. Find the cheapest chain through the layers by dynamic programming.

If a layer has no solution, the failure reason is ``unreachable`` or
``joint_limit``, as in the per-point check. If a layer has solutions but no
edge crosses from the previous layer, the reason is ``discontinuous``: the arm
can reach both waypoints, but not in one continuous motion.

Collision is still not part of this check (PROJECT.md 16.4).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from workcellfit.kinematics.fk import forward_kinematics
from workcellfit.kinematics.ik import inverse_kinematics
from workcellfit.kinematics.jacobian import jacobian_from_state
from workcellfit.kinematics.manipulability import yoshikawa
from workcellfit.placement.feasibility import (
    DISCONTINUOUS,
    JOINT_LIMIT,
    UNREACHABLE,
    PlacementCriteria,
    WaypointFailure,
    joint_margin,
    max_reach,
)
from workcellfit.robots.model import RobotModel
from workcellfit.tasks.seam import Seam
from workcellfit.transform import invert

DEFAULT_MAX_JOINT_JUMP = np.radians(40.0)


@dataclass(frozen=True, eq=False)
class PathResult:
    """Outcome of the path-continuous check for one base pose.

    ``q_path`` is the chosen configuration at every waypoint, or ``None``
    when the check did not reach the last waypoint. ``max_joint_step`` is the
    largest single joint change along the chosen path, in radians.
    """

    base_pose: np.ndarray
    pass_rate: float
    failures: tuple[WaypointFailure, ...]
    q_path: tuple[np.ndarray, ...] | None
    max_joint_step: float | None
    reach_margin: float | None
    joint_margin: float | None
    min_manipulability: float | None
    required_pass_rate: float = 1.0
    continuous: bool = False

    @property
    def feasible(self) -> bool:
        return (
            self.continuous
            and self.pass_rate >= self.required_pass_rate - 1e-12
        )


def _same_configuration(a: np.ndarray, b: np.ndarray, tolerance: float = 1e-6) -> bool:
    """True when two joint vectors describe the same pose up to full turns."""
    delta = (a - b + np.pi) % (2.0 * np.pi) - np.pi
    return bool(np.max(np.abs(delta)) <= tolerance)


def _add_unique(store: list[np.ndarray], q: np.ndarray) -> None:
    if not any(_same_configuration(q, existing) for existing in store):
        store.append(q)


def _layer(
    model: RobotModel,
    frames: np.ndarray,
    seeds: list[np.ndarray],
    *,
    criteria: PlacementCriteria,
    tcp_offset: np.ndarray | None,
    restarts: int,
    rng: np.random.Generator,
) -> tuple[list[np.ndarray], bool]:
    """All distinct valid solutions at one waypoint, and whether any missed the margin."""
    found: list[np.ndarray] = []
    limited = False
    for frame in frames:
        for seed in [None, *seeds]:
            result = inverse_kinematics(
                model,
                frame,
                seed=seed,
                tcp_offset=tcp_offset,
                margin_fraction=0.0,
                restarts=restarts,
                rng=rng,
            )
            if not result.success:
                continue
            if model.within_limits(result.q, criteria.joint_limit_margin):
                _add_unique(found, result.q)
            else:
                limited = True
    return found, limited


def _reached_metrics(
    model: RobotModel, q_path: list[np.ndarray]
) -> tuple[float | None, float, float, float]:
    reach = max_reach(model)
    radii = [float(np.linalg.norm(forward_kinematics(model, q).position)) for q in q_path]
    reach_margin = min(radius / reach for radius in radii) if reach > 0.0 else None
    limit_margin = min(joint_margin(model, q) for q in q_path)
    manipulability = min(
        yoshikawa(jacobian_from_state(model, forward_kinematics(model, q))) for q in q_path
    )
    steps = [
        float(np.max(np.abs(np.asarray(later) - np.asarray(earlier))))
        for earlier, later in zip(q_path, q_path[1:])
    ]
    return reach_margin, limit_margin, manipulability, max(steps, default=0.0)


def solve_path(
    model: RobotModel,
    targets: np.ndarray,
    base_pose: np.ndarray,
    *,
    criteria: PlacementCriteria = PlacementCriteria(),
    tcp_offset: np.ndarray | None = None,
    restarts: int = 3,
    rng: np.random.Generator | None = None,
    max_joint_jump: float = DEFAULT_MAX_JOINT_JUMP,
    seeds_per_layer: int = 2,
) -> PathResult:
    """Find the cheapest continuous chain of IK solutions through ``targets``.

    ``targets`` is ``(waypoints, spin_samples, 4, 4)`` in world coordinates.
    ``max_joint_jump`` is the largest allowed change of any single joint
    between two neighbouring waypoints, in radians.
    """
    targets = np.asarray(targets, dtype=float)
    if targets.ndim != 4 or targets.shape[2:] != (4, 4) or targets.shape[0] == 0:
        raise ValueError("targets must be (waypoints, samples, 4, 4)")
    base_pose = np.asarray(base_pose, dtype=float)
    if base_pose.shape != (4, 4):
        raise ValueError("base_pose must be a 4x4 transform")
    if not max_joint_jump > 0.0:
        raise ValueError("max_joint_jump must be positive")
    if int(seeds_per_layer) < 0:
        raise ValueError("seeds_per_layer must not be negative")

    rng = np.random.default_rng(0) if rng is None else rng
    into_base = invert(base_pose)

    layers: list[list[np.ndarray]] = []
    costs: list[np.ndarray] = []
    parents: list[np.ndarray] = []

    for index, frames in enumerate(targets):
        seeds: list[np.ndarray] = []
        if costs:
            order = np.argsort(costs[-1])[: max(0, int(seeds_per_layer))]
            seeds = [layers[-1][position] for position in order]
        solutions, limited = _layer(
            model,
            into_base @ frames,
            seeds,
            criteria=criteria,
            tcp_offset=tcp_offset,
            restarts=restarts,
            rng=rng,
        )
        if not solutions:
            reason = JOINT_LIMIT if limited else UNREACHABLE
            return PathResult(
                base_pose=base_pose,
                pass_rate=index / len(targets),
                failures=(WaypointFailure(index, reason),),
                q_path=None,
                max_joint_step=None,
                reach_margin=None,
                joint_margin=None,
                min_manipulability=None,
                required_pass_rate=criteria.required_waypoint_pass_rate,
            )
        layers.append(solutions)

        if index == 0:
            costs.append(np.zeros(len(solutions)))
            parents.append(np.full(len(solutions), -1, dtype=int))
            continue

        previous = np.array(layers[-2])
        current = np.array(solutions)
        steps = np.abs(current[None, :, :] - previous[:, None, :]).max(axis=2)
        distances = np.linalg.norm(current[None, :, :] - previous[:, None, :], axis=2)
        allowed = steps <= max_joint_jump
        if not allowed.any():
            return PathResult(
                base_pose=base_pose,
                pass_rate=index / len(targets),
                failures=(WaypointFailure(index, DISCONTINUOUS),),
                q_path=None,
                max_joint_step=None,
                reach_margin=None,
                joint_margin=None,
                min_manipulability=None,
                required_pass_rate=criteria.required_waypoint_pass_rate,
            )
        total = np.where(allowed, costs[-1][:, None] + distances, np.inf)
        parent = np.argmin(total, axis=0)
        costs.append(total[parent, np.arange(len(solutions))])
        parents.append(parent)

    position = int(np.argmin(costs[-1]))
    q_path: list[np.ndarray] = [layers[-1][position]]
    for index in range(len(layers) - 1, 0, -1):
        position = int(parents[index][position])
        q_path.append(layers[index - 1][position])
    q_path.reverse()

    reach_margin, limit_margin, manipulability, max_step = _reached_metrics(model, q_path)
    return PathResult(
        base_pose=base_pose,
        pass_rate=1.0,
        failures=(),
        q_path=tuple(q_path),
        max_joint_step=max_step,
        reach_margin=reach_margin,
        joint_margin=limit_margin,
        min_manipulability=manipulability,
        required_pass_rate=criteria.required_waypoint_pass_rate,
        continuous=True,
    )


def evaluate_path(
    model: RobotModel,
    seam: Seam,
    base_pose: np.ndarray,
    *,
    part_pose: np.ndarray | None = None,
    criteria: PlacementCriteria = PlacementCriteria(),
    tcp_offset: np.ndarray | None = None,
    restarts: int = 3,
    rng: np.random.Generator | None = None,
    max_joint_jump: float = DEFAULT_MAX_JOINT_JUMP,
    seeds_per_layer: int = 2,
) -> PathResult:
    """Run the path-continuous check for one base pose and one seam."""
    return solve_path(
        model,
        seam.frames(part_pose),
        base_pose,
        criteria=criteria,
        tcp_offset=tcp_offset,
        restarts=restarts,
        rng=rng,
        max_joint_jump=max_joint_jump,
        seeds_per_layer=seeds_per_layer,
    )
